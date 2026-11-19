#include "robotclient.h"

#include <QJsonDocument>
#include <QRegularExpression>
#include <QSerialPortInfo>
#include <QTimer>

RobotClient::RobotClient(QObject *parent) : QObject(parent) {
  connect(&m_port, &QSerialPort::readyRead, this, &RobotClient::onReadyRead);
  connect(&m_port, &QSerialPort::errorOccurred, this,
          &RobotClient::onSerialError);
}

RobotClient::~RobotClient() {
  if (m_port.isOpen())
    m_port.close();
}

QStringList RobotClient::availablePorts() {
  // Linux liệt kê cả ~32 cổng ảo /dev/ttyS0.. không có thiết bị thật -> combo
  // sẽ chọn nhầm /dev/ttyS0. Chỉ lấy cổng USB-serial (CP210x, CH340, FTDI...).
  QStringList usb;
  QStringList all;
  for (const QSerialPortInfo &info : QSerialPortInfo::availablePorts()) {
    all << info.systemLocation();
    if (info.hasVendorIdentifier())
      usb << info.systemLocation();
  }

  QStringList &list = usb.isEmpty() ? all : usb;
  list.sort();
  return list;
}

QJsonObject RobotClient::makeError(const QString &code, const QString &msg) {
  QJsonObject o;
  o["ok"] = false;
  o["error"] = code;
  o["msg"] = msg;
  return o;
}

QString RobotClient::errorText(const QJsonObject &resp) {
  QString text = resp.value("msg").toString();
  if (text.isEmpty())
    text = "loi khong ro";

  QStringList extra;
  const QString err = resp.value("error").toString();
  const QString detail = resp.value("detail").toString();
  const QString param = resp.value("param").toString();
  if (!err.isEmpty())
    extra << err;
  if (!detail.isEmpty())
    extra << detail;
  if (!param.isEmpty())
    extra << ("param=" + param);

  if (!extra.isEmpty())
    text += " (" + extra.join(" / ") + ")";
  return text;
}

// ============================================================================
// Kết nối
// ============================================================================

void RobotClient::connectToPort(const QString &portName, int baud) {
  disconnectPort();

  m_port.setPortName(portName);
  m_port.setBaudRate(baud);
  m_port.setDataBits(QSerialPort::Data8);
  m_port.setParity(QSerialPort::NoParity);
  m_port.setStopBits(QSerialPort::OneStop);
  m_port.setFlowControl(QSerialPort::NoFlowControl);

  if (!m_port.open(QIODevice::ReadWrite)) {
    emit connectFailed(m_port.errorString());
    return;
  }

  // Nhả DTR/RTS để mạch auto-reset của board ESP32 không giữ chip ở trạng thái
  // reset
  m_port.setDataTerminalReady(false);
  m_port.setRequestToSend(false);
  m_port.clear();
  m_buffer.clear();

  ++m_handshakeId;
  m_handshakeTries = 0;
  handshake();
}

void RobotClient::handshake() {
  if (!m_port.isOpen())
    return;

  const int hid = m_handshakeId;

  // Mở cổng có thể làm ESP32 reset (mất ~2 s), nên thử lại vài lần
  send(
      "ping", QJsonObject(),
      [this, hid](const QJsonObject &r) {
        if (hid != m_handshakeId || !m_port.isOpen())
          return; // đã ngắt hoặc đã có kết nối mới

        if (r.value("ok").toBool()) {
          m_connected = true;
          emit pingOk(r);
          emit connectionChanged(true);
          return;
        }

        if (++m_handshakeTries < 6) {
          QTimer::singleShot(400, this, [this, hid]() {
            if (hid == m_handshakeId)
              handshake();
          });
          return;
        }

        disconnectPort();
        emit connectFailed(
            "ESP32 khong tra loi ping: kiem tra cong, baud 115200, "
            "firmware co JSON");
      },
      1200);
}

void RobotClient::disconnectPort() {
  ++m_handshakeId; // bỏ qua mọi handshake đang chờ

  const bool wasConnected = m_connected;
  m_connected = false;

  if (m_port.isOpen())
    m_port.close();
  m_buffer.clear();

  failAllPending("disconnected", "da ngat ket noi");

  if (wasConnected)
    emit connectionChanged(false);
}

void RobotClient::onSerialError(QSerialPort::SerialPortError error) {
  switch (error) {
  case QSerialPort::ResourceError:
  case QSerialPort::DeviceNotFoundError:
  case QSerialPort::WriteError:
  case QSerialPort::ReadError:
    if (m_port.isOpen()) {
      const QString reason = m_port.errorString();
      disconnectPort();
      emit portError(reason);
    }
    break;
  default:
    break;
  }
}

// ============================================================================
// Gửi / nhận
// ============================================================================

void RobotClient::send(const QString &cmd, const QJsonObject &params,
                       Callback cb, int timeoutMs) {
  if (!m_port.isOpen()) {
    if (cb)
      cb(makeError("not_connected", "chua ket noi ESP32"));
    return;
  }

  const int seq = ++m_seq;

  QJsonObject obj = params;
  obj["cmd"] = cmd;
  obj["seq"] = seq;

  const QByteArray line = QJsonDocument(obj).toJson(QJsonDocument::Compact);
  emit traffic("TX", QString::fromUtf8(line));

  m_pending.insert(seq, cb ? cb : Callback([](const QJsonObject &) {}));

  // '\n' đứng trước: kết thúc mọi ký tự rác còn lại trong bộ đệm của ESP32
  m_port.write("\n" + line + "\n");

  QTimer::singleShot(timeoutMs, this, [this, seq]() { onTimeout(seq); });
}

void RobotClient::onTimeout(int seq) {
  if (!m_pending.contains(seq))
    return; // đã có phản hồi

  Callback cb = m_pending.take(seq);
  cb(makeError("ui_timeout", "ESP32 khong tra loi trong thoi gian cho"));
}

void RobotClient::failAllPending(const QString &errorCode, const QString &msg) {
  const QHash<int, Callback> pending = m_pending;
  m_pending.clear();

  for (const Callback &cb : pending)
    cb(makeError(errorCode, msg));
}

void RobotClient::onReadyRead() {
  m_buffer.append(m_port.readAll());

  int nl;
  while ((nl = m_buffer.indexOf('\n')) >= 0) {
    const QByteArray raw = m_buffer.left(nl);
    m_buffer.remove(0, nl + 1);
    processLine(QString::fromUtf8(raw));
  }

  // Chặn bộ đệm phình vô hạn nếu không có '\n'
  if (m_buffer.size() > 65536)
    m_buffer.clear();
}

void RobotClient::processLine(QString line) {
  // ESP_LOG tô màu bằng mã ANSI -> bỏ đi cho dễ đọc
  static const QRegularExpression ansi("\\x1B\\[[0-9;]*[A-Za-z]");
  line.remove(ansi);
  line = line.trimmed();

  if (line.isEmpty())
    return;

  // Dấu nhắc "> " của lệnh text có thể dính liền dòng JSON đầu tiên
  if (line.startsWith("> {"))
    line = line.mid(2);

  if (line.startsWith('{')) {
    QJsonParseError perr;
    const QJsonDocument doc = QJsonDocument::fromJson(line.toUtf8(), &perr);

    if (perr.error == QJsonParseError::NoError && doc.isObject()) {
      const QJsonObject obj = doc.object();
      emit traffic("RX", line);

      if (obj.contains("event")) {
        emit eventReceived(obj);
        return;
      }

      const int seq = obj.value("seq").toInt(-1);
      if (m_pending.contains(seq)) {
        Callback cb = m_pending.take(seq);
        cb(obj);
      } else {
        emit logLine("(phan hoi khong khop yeu cau) " + line);
      }
      return;
    }
    // JSON hỏng (mất ký tự trên đường truyền) -> coi như log
  }

  if (line == ">")
    return;

  emit logLine(line);
}
