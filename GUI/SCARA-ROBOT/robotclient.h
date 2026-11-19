#ifndef ROBOTCLIENT_H
#define ROBOTCLIENT_H

#include <QByteArray>
#include <QHash>
#include <QJsonObject>
#include <QObject>
#include <QSerialPort>
#include <QString>
#include <QStringList>
#include <functional>

/*
 * RobotClient - giao tiếp JSON qua cổng nối tiếp với ESP32.
 *
 * Qt CHỈ gửi lệnh và hiển thị kết quả. Mọi logic robot (xung, tỷ số truyền,
 * động học, giới hạn, tìm Home) nằm ở ESP32. Giao thức xem đầu file
 * main/json_api.c của firmware.
 *
 *  - Yêu cầu : {"cmd":"...", ...tham số, "seq":N}\n
 *  - Phản hồi: {"ok":true|false,"cmd":"...","seq":N, ...}\n  (khớp theo seq)
 *  - Sự kiện : {"event":"home_done",...}\n                    (không có seq)
 *  - Dòng KHÔNG bắt đầu bằng '{' là log của ESP32 (ESP_LOG / printf): chuyển
 *    sang tín hiệu logLine() để hiện trong Monitor, giúp thấy nguyên nhân lỗi
 *    của driver.
 */
class RobotClient : public QObject {
  Q_OBJECT

public:
  using Callback = std::function<void(const QJsonObject &)>;

  explicit RobotClient(QObject *parent = nullptr);
  ~RobotClient() override;

  bool isConnected() const { return m_connected; }
  bool hasPendingRequests() const { return !m_pending.isEmpty(); }

  // Danh sách cổng nối tiếp đang có trên máy (vd /dev/ttyUSB0)
  static QStringList availablePorts();

  // Mở cổng rồi bắt tay bằng "ping" (thử lại vài lần vì ESP32 có thể đang
  // reset)
  void connectToPort(const QString &portName, int baud);
  void disconnectPort();

  /*
   * Gửi 1 lệnh. cb được gọi đúng 1 lần:
   *  - khi có phản hồi khớp seq, hoặc
   *  - khi hết timeoutMs / mất kết nối (phản hồi giả {"ok":false,"error":
   *    "ui_timeout" | "not_connected" | "disconnected"}).
   */
  void send(const QString &cmd, const QJsonObject &params = QJsonObject(),
            Callback cb = {}, int timeoutMs = 5000);

  // Câu mô tả lỗi để in log: "msg (error / detail)"
  static QString errorText(const QJsonObject &resp);

signals:
  void connectionChanged(bool connected);
  void connectFailed(const QString &reason);
  void
  portError(const QString &reason); // lỗi cổng khi đang kết nối (rút cáp...)
  void pingOk(const QJsonObject &resp);         // phản hồi ping (có limits)
  void eventReceived(const QJsonObject &event); // vd home_done
  void logLine(const QString &text);            // dòng không phải JSON từ ESP32
  void traffic(const QString &direction, const QString &json); // "TX" / "RX"

private:
  void onReadyRead();
  void onSerialError(QSerialPort::SerialPortError error);
  void processLine(QString line);
  void onTimeout(int seq);
  void failAllPending(const QString &errorCode, const QString &msg);
  void handshake();
  static QJsonObject makeError(const QString &code, const QString &msg);

  QSerialPort m_port;
  QByteArray m_buffer;
  QHash<int, Callback> m_pending;
  int m_seq = 0;
  bool m_connected = false;
  int m_handshakeTries = 0;
  int m_handshakeId = 0; // đổi mỗi lần kết nối để bỏ qua handshake cũ
};

#endif // ROBOTCLIENT_H
