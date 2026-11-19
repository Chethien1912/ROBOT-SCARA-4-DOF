#include "mainwindow.h"
#include "ui_mainwindow.h"
#include "scara_kin.h"
#include <QJsonValue>
#include <QMessageBox>
#include <QSignalBlocker>

// Tốc độ VẼ 3D khi đuổi theo đích (độ/s hoặc mm/s). Chỉ là hiệu ứng hiển thị,
// KHÔNG phải tốc độ thật của robot (tốc độ thật là rpm gửi cho ESP32).
static constexpr double kViewSpeed = 90.0;

// ============================================================================
// Hiển thị
// ============================================================================

void MainWindow::addMonitor(const QString &text)
{
    ui->MonitorView->appendPlainText(text);
    ui->MonitorView->moveCursor(QTextCursor::End);
}

void MainWindow::setConnectionStatus(int status)
{
    if (status == 1) {
        ui->Led_Status->setPixmap(QPixmap(":/prefix1/ON.png"));
    } else {
        ui->Led_Status->setPixmap(QPixmap(":/prefix1/OFF.png"));
    }
}

void MainWindow::updateConnectUi(bool connected)
{
    setConnectionStatus(connected ? 1 : 0);
    ui->Button_connect->setEnabled(true);
    ui->Button_connect->setText(connected ? "DISCONNECT" : "CONNECT");
    ui->Port->setEnabled(!connected);
    ui->Baud->setEnabled(!connected);
}

// Liệt kê cổng nối tiếp thật trên máy; không có thì giữ danh sách gợi ý
void MainWindow::refreshPorts()
{
    const QString current = ui->Port->currentText();
    QStringList ports = RobotClient::availablePorts();
    if (ports.isEmpty())
        ports = {"/dev/ttyUSB0", "/dev/ttyUSB1", "/dev/ttyACM0", "/dev/ttyACM1"};

    ui->Port->clear();
    ui->Port->addItems(ports);
    const int idx = ui->Port->findText(current);
    if (idx >= 0)
        ui->Port->setCurrentIndex(idx);
}

// LED servo: xanh = ESP32 xác nhận ON, trắng = xác nhận OFF
void MainWindow::setServoUi(int index, bool on)
{
    m_servoBtn[index]->setToolTip(on ? "Driver xác nhận Servo ON"
                                       : "Driver xác nhận Servo OFF");
    {
        QSignalBlocker b(m_servoBtn[index]);
        m_servoBtn[index]->setChecked(on);
    }
    m_servoLed[index]->setStyleSheet(on ? "background-color: #18FF3F;"
                                          "border-radius: 15px;"
                                        : "background-color: white;"
                                          "border-radius: 15px;");
}

// LED xám = chưa biết trạng thái thật (chưa kết nối / đọc lỗi)
void MainWindow::setServoUnknown(int index)
{
    m_servoBtn[index]->setToolTip("Chưa đọc được trạng thái servo hiện tại");
    {
        QSignalBlocker b(m_servoBtn[index]);
        m_servoBtn[index]->setChecked(false);
    }
    m_servoLed[index]->setStyleSheet("background-color: #bdbdbd;"
                                     "border-radius: 15px;");
}

// Chỉ cho chạy khi: đã kết nối + đã START + không đang tìm Home.
// STOP / EMERGENCY luôn dùng được. Servo ON/OFF không bị khóa.
void MainWindow::updateMotionEnabled()
{
    const bool enabled = m_robot.isConnected() && m_armed && m_homePending.isEmpty();
    ui->Button_Move->setEnabled(enabled);
    ui->Button_send->setEnabled(enabled);
    ui->Button_Gohome->setEnabled(enabled);
    ui->Button_sethome->setEnabled(m_robot.isConnected() && m_armed && m_homePending.isEmpty());
    for (int i = 0; i < 4; ++i)
        m_relayBtn[i]->setEnabled(m_robot.isConnected() && m_armed);
}

// START do ESP32 xác nhận. Nút START chỉ phản ánh trạng thái đó.
void MainWindow::setArmed(bool armed)
{
    m_armed = armed;
    {
        QSignalBlocker b(ui->Button_start);
        ui->Button_start->setChecked(armed);
    }
    updateMotionEnabled();
}

// Trạng thái relay do ESP32 báo (GPIO của chính ESP32)
void MainWindow::setRelayStates(const QJsonArray &relays)
{
    for (int i = 0; i < 4 && i < relays.size(); ++i) {
        QSignalBlocker b(m_relayBtn[i]);
        m_relayBtn[i]->setChecked(relays[i].toBool());
    }
}

// X, Y, Z lấy từ FK của ESP32 (phi ESP32 không trả -> để trống)
void MainWindow::showPose(const QJsonObject &resp)
{
    if (resp.contains("x"))
        ui->input_x->setText(QString::number(resp.value("x").toDouble(), 'f', 2));
    if (resp.contains("y"))
        ui->input_y->setText(QString::number(resp.value("y").toDouble(), 'f', 2));
    if (resp.contains("z"))
        ui->input_z->setText(QString::number(resp.value("z").toDouble(), 'f', 2));
}

// Điền góc ESP32 trả về vào ô nhập và slider (chặn tín hiệu để không ghi đè)
void MainWindow::showJointInputs(const QJsonArray &q)
{
    if (q.size() != 4)
        return;

    QLineEdit *ed[4] = {ui->Degree_joint1, ui->Degree_joint2,
                        ui->Degree_joint3, ui->Degree_joint4};
    QSlider *sl[4] = {ui->Degree_joint1_slider, ui->Degree_joint2_slider,
                      ui->Degree_joint3_slider, ui->Degree_joint4_slider};

    for (int i = 0; i < 4; ++i) {
        ed[i]->setText(QString::number(q[i].toDouble(), 'f', 2));
        QSignalBlocker b(sl[i]);
        sl[i]->setValue(qRound(q[i].toDouble()));
    }
}

// Đặt đích vẽ 3D = góc ESP32 vừa xác nhận
void MainWindow::setJointTargets(const QJsonArray &q)
{
    if (q.size() != 4)
        return;

    for (int i = 0; i < 4; ++i)
        m_tgt[i] = q[i].toDouble();
    m_timer.start();
}

// Giới hạn khớp do ESP32 gửi trong "ping" -> khoảng slider
void MainWindow::applyLimits(const QJsonObject &pingResp)
{
    const QJsonObject lim = pingResp.value("limits").toObject();
    if (lim.isEmpty())
        return;

    auto range = [&](const char *key, double &lo, double &hi) {
        const QJsonArray a = lim.value(key).toArray();
        if (a.size() == 2) {
            lo = a[0].toDouble();
            hi = a[1].toDouble();
        }
    };

    scara::Limits &L = scara::g_lim;
    range("q1", L.q1Min, L.q1Max);
    range("q2", L.q2Min, L.q2Max);
    range("q3", L.q3Min, L.q3Max);
    range("q4", L.q4Min, L.q4Max);

    ui->Degree_joint1_slider->setRange(qRound(L.q1Min), qRound(L.q1Max));
    ui->Degree_joint2_slider->setRange(qRound(L.q2Min), qRound(L.q2Max));
    ui->Degree_joint3_slider->setRange(qRound(L.q3Min), qRound(L.q3Max));
    ui->Degree_joint4_slider->setRange(qRound(L.q4Min), qRound(L.q4Max));
}

// Ghi lỗi ra Monitor: msg + mã lỗi + từng ID lỗi (khi lệnh gửi cho "all")
void MainWindow::logError(const QString &what, const QJsonObject &resp)
{
    addMonitor("[LỖI] " + what + ": " + RobotClient::errorText(resp));

    // ESP32 báo chưa START (vd vừa reset) -> khóa lại giao diện cho khớp
    if (resp.value("error").toString() == "not_started")
        setArmed(false);

    const QJsonArray results = resp.value("results").toArray();
    for (const QJsonValue &v : results) {
        const QJsonObject r = v.toObject();
        if (!r.value("ok").toBool())
            addMonitor(QString("      J%1: %2").arg(r.value("id").toInt())
                           .arg(RobotClient::errorText(r)));
    }

    ui->statusbar->showMessage(what + ": " + resp.value("msg").toString(), 6000);
}

bool MainWindow::requireConnection()
{
    if (m_robot.isConnected())
        return true;

    ui->statusbar->showMessage("Chưa kết nối ESP32 (bấm CONNECT)", 4000);
    return false;
}

// ============================================================================
// Servo ON/OFF: LED chỉ đổi theo dữ liệu trạng thái thật của driver
// ============================================================================

void MainWindow::setupServoButton(int index)
{
    connect(m_servoBtn[index], &QPushButton::clicked,
            this, [this, index](bool checked) { onServoClicked(index, checked); });
}

void MainWindow::onServoClicked(int index, bool wantOn)
{
    QPushButton *btn = m_servoBtn[index];

    // Nút tự lật khi bấm -> trả về trạng thái cũ, chờ ESP32 xác nhận mới đổi
    {
        QSignalBlocker b(btn);
        btn->setChecked(!wantOn);
    }

    if (!requireConnection())
        return;

    if (m_servoPending[index])
        return;

    m_servoPending[index] = true;
    ++m_servoRevision[index]; // phản hồi status cũ không được ghi đè lệnh mới
    btn->setEnabled(false);
    m_servoLed[index]->setStyleSheet("background-color: #ffc107;"
                                    "border-radius: 15px;");
    btn->setToolTip("Đang chờ driver xác nhận trạng thái servo");

    QJsonObject params;
    params["id"] = index + 1;
    params["on"] = wantOn;

    m_robot.send("servo", params, [this, index, wantOn](const QJsonObject &r) {
        m_servoPending[index] = false;
        m_servoBtn[index]->setEnabled(m_robot.isConnected());
        m_servoBtn[index]->setToolTip(QString());
        if (!m_robot.isConnected()) {
            setServoUnknown(index);
            return;
        }

        // Thiếu dữ liệu / timeout thì trạng thái chưa biết, không đoán theo lệnh.
        if (r.value("servo_on").isBool())
            setServoUi(index, r.value("servo_on").toBool());
        else
            setServoUnknown(index);

        if (r.value("ok").toBool() && r.value("servo_on").isBool()) {
            addMonitor(QString("SERVO_%1 : %2 (ESP32 xác nhận)")
                           .arg(index + 1).arg(r.value("servo_on").toBool() ? "ON" : "OFF"));
        } else {
            logError(QString("SERVO_%1 %2").arg(index + 1).arg(wantOn ? "ON" : "OFF"), r);
        }

        refreshStatus(false); // xác nhận lại cả khi lệnh timeout / not_confirmed
    }, 8000);
}

// ============================================================================
// Relay 1~4: nút chỉ đổi khi ESP32 báo trạng thái relay sau lệnh
// ============================================================================

void MainWindow::setupRelayButton(int index)
{
    connect(m_relayBtn[index], &QPushButton::clicked,
            this, [this, index](bool checked) { onRelayClicked(index, checked); });
}

void MainWindow::onRelayClicked(int index, bool wantOn)
{
    QPushButton *btn = m_relayBtn[index];

    // Trả về trạng thái cũ, chờ ESP32 xác nhận mới đổi
    {
        QSignalBlocker b(btn);
        btn->setChecked(!wantOn);
    }

    if (!requireConnection())
        return;

    btn->setEnabled(false);

    QJsonObject params;
    params["n"] = index + 1;
    params["on"] = wantOn;

    m_robot.send("relay", params, [this, index, wantOn](const QJsonObject &r) {
        updateMotionEnabled();

        if (!r.value("ok").toBool()) {
            logError(QString("RELAY_%1 %2").arg(index + 1).arg(wantOn ? "ON" : "OFF"), r);
            return;
        }

        setRelayStates(r.value("relays").toArray());
        addMonitor(QString("RELAY_%1 : %2 (ESP32 xác nhận)")
                       .arg(index + 1).arg(wantOn ? "ON" : "OFF"));
    });
}

void MainWindow::refreshRelays()
{
    m_robot.send("relay", QJsonObject(), [this](const QJsonObject &r) {
        if (r.value("ok").toBool())
            setRelayStates(r.value("relays").toArray());
        else
            logError("Đọc relay", r);
    });
}

// ============================================================================
// Đọc trạng thái thật từ ESP32
// ============================================================================

void MainWindow::syncFromRobot()
{
    refreshStatus();
    refreshPose();
    refreshRelays();
}

void MainWindow::refreshStatus(bool reportErrors)
{
    if (!m_robot.isConnected() || m_statusPending || m_robot.hasPendingRequests())
        return;

    m_statusPending = true;
    const auto revisions = m_servoRevision;
    m_robot.send("status", QJsonObject(), [this, revisions, reportErrors](const QJsonObject &r) {
        m_statusPending = false;
        if (!m_robot.isConnected())
            return;

        if (r.contains("armed"))
            setArmed(r.value("armed").toBool());

        // Xử lý từng ID dù phản hồi tổng có lỗi; các trục còn lại vẫn đọc được.
        for (int i = 0; i < 4; ++i)
            if (!m_servoPending[i] && revisions[i] == m_servoRevision[i])
                setServoUnknown(i);

        const QJsonArray results = r.value("results").toArray();
        for (const QJsonValue &v : results) {
            const QJsonObject s = v.toObject();
            const int idx = s.value("id").toInt() - 1;
            if (idx < 0 || idx > 3)
                continue;
            if (m_servoPending[idx] || revisions[idx] != m_servoRevision[idx])
                continue;

            if (s.value("ok").toBool() && s.value("servo_on").isBool()) {
                setServoUi(idx, s.value("servo_on").toBool());
            } else if (reportErrors) {
                setServoUnknown(idx);
                addMonitor(QString("[LỖI] SERVO_%1: %2")
                               .arg(idx + 1).arg(RobotClient::errorText(s)));
            }
        }
        if (reportErrors && !r.value("ok").toBool())
            logError("Đọc trạng thái servo", r);
    }, 8000);
}

// Góc lệnh gần nhất + X Y Z do ESP32 tính (không phải encoder)
void MainWindow::refreshPose()
{
    m_robot.send("fk", QJsonObject(), [this](const QJsonObject &r) {
        if (!r.value("ok").toBool()) {
            logError("Đọc vị trí robot", r);
            return;
        }

        const QJsonArray q = r.value("q").toArray();
        showJointInputs(q);
        showPose(r);
        setJointTargets(q);
    });
}

// ============================================================================
// Constructor
// ============================================================================

MainWindow::MainWindow(QWidget *parent)
    : QMainWindow(parent)
    , ui(new Ui::MainWindow)
{
    ui->setupUi(this);
    // Đọc trạng thái định kỳ tạo traffic liên tục; giữ bộ nhớ log có giới hạn.
    ui->MonitorView->setMaximumBlockCount(2000);
    ui->CommandView->setMaximumBlockCount(2000);

    // ======================================
    // HOME
    connect(ui->Button_home, &QPushButton::clicked,
            this, [this]() {
                ui->stackedWidget->setCurrentIndex(0);
            });

    // VIEW
    connect(ui->Button_view, &QPushButton::clicked,
            this, [this]() {
                ui->stackedWidget->setCurrentIndex(1);
            });

    // WARNING
    connect(ui->Button_warning, &QPushButton::clicked,
            this, [this]() {
                ui->stackedWidget->setCurrentIndex(2);
            });

    // SETTING
    connect(ui->Button_setting, &QPushButton::clicked,
            this, [this]() {
                ui->stackedWidget->setCurrentIndex(3);
            });

    // LOG OUT
    connect(ui->Button_logout, &QPushButton::clicked,
            this, &QMainWindow::close);

    // ON OFF Servo (LED xám cho tới khi ESP32 báo trạng thái thật)
    m_servoBtn[0] = ui->Button_servo1; m_servoLed[0] = ui->Status_servo1;
    m_servoBtn[1] = ui->Button_servo2; m_servoLed[1] = ui->Status_servo2;
    m_servoBtn[2] = ui->Button_servo3; m_servoLed[2] = ui->Status_servo3;
    m_servoBtn[3] = ui->Button_servo4; m_servoLed[3] = ui->Status_servo4;
    for (int i = 0; i < 4; ++i) {
        setupServoButton(i);
        setServoUnknown(i);
        m_servoBtn[i]->setEnabled(false);
    }

    // Relay 1~4 (khóa cho tới khi START)
    m_relayBtn[0] = ui->Button_relay1;
    m_relayBtn[1] = ui->Button_relay2;
    m_relayBtn[2] = ui->Button_relay3;
    m_relayBtn[3] = ui->Button_relay4;
    for (int i = 0; i < 4; ++i)
        setupRelayButton(i);

    // Qcombox baud rate, port (ESP32 dùng 115200)
    ui->Baud->addItems({
        "9600",
        "19200",
        "38400",
        "57600",
        "115200"
    });
    ui->Baud->setCurrentText("115200");
    refreshPorts();
    updateConnectUi(false);

    connect(ui->Button_connect, &QPushButton::clicked,
            this, &MainWindow::onConnectClicked);

    // ================== Giao tiếp ESP32 ==================
    connect(&m_robot, &RobotClient::connectionChanged, this, [this](bool connected) {
        updateConnectUi(connected);
        if (connected) {
            for (int i = 0; i < 4; ++i)
                m_servoBtn[i]->setEnabled(true);
            addMonitor("Đã kết nối ESP32");
            ui->statusbar->showMessage("Đã kết nối ESP32", 3000);
            syncFromRobot();
            m_statusTimer.start();
        } else {
            m_statusTimer.stop();
            addMonitor("Đã ngắt kết nối ESP32");
            for (int i = 0; i < 4; ++i) {
                ++m_servoRevision[i];
                m_servoPending[i] = false;
                m_servoBtn[i]->setEnabled(false);
                setServoUnknown(i);
                QSignalBlocker b(m_relayBtn[i]);
                m_relayBtn[i]->setChecked(false);
            }
            m_homePending.clear();
            setArmed(false);
        }
    });
    connect(&m_robot, &RobotClient::connectFailed, this, [this](const QString &reason) {
        updateConnectUi(false);
        addMonitor("[LỖI] Không kết nối được: " + reason);
        ui->statusbar->showMessage("Không kết nối được: " + reason, 6000);
    });
    connect(&m_robot, &RobotClient::portError, this, [this](const QString &reason) {
        updateConnectUi(false);
        addMonitor("[LỖI] Cổng nối tiếp: " + reason);
        ui->statusbar->showMessage("Cổng nối tiếp: " + reason, 6000);
    });
    connect(&m_robot, &RobotClient::pingOk, this, [this](const QJsonObject &r) {
        applyLimits(r);
        setArmed(r.value("armed").toBool());   // START do ESP32 giữ
    });
    connect(&m_robot, &RobotClient::eventReceived, this, &MainWindow::onRobotEvent);
    // Log của ESP32 (kể cả nguyên nhân lỗi driver) -> MonitorView
    connect(&m_robot, &RobotClient::logLine, this, [this](const QString &text) {
        addMonitor("[ESP32] " + text);
    });
    // Lệnh JSON gửi / nhận -> CommandView
    connect(&m_robot, &RobotClient::traffic, this,
            [this](const QString &dir, const QString &json) {
        ui->CommandView->appendPlainText(dir + ": " + json);
        ui->CommandView->moveCursor(QTextCursor::End);
    });

    // ================== Robot 3D ==================
    // Thay ROBOTVIEW bằng robot 3D
    m_scara = ui->robot3d;

    // Slider theo giới hạn khớp (đồng bộ ESP32, được ping ghi đè khi kết nối)
    const scara::Limits &L = scara::g_lim;
    ui->Degree_joint1_slider->setRange(qRound(L.q1Min), qRound(L.q1Max));
    ui->Degree_joint2_slider->setRange(qRound(L.q2Min), qRound(L.q2Max));
    ui->Degree_joint3_slider->setRange(qRound(L.q3Min), qRound(L.q3Max));
    ui->Degree_joint4_slider->setRange(qRound(L.q4Min), qRound(L.q4Max));

    QSlider *sl[4] = {ui->Degree_joint1_slider, ui->Degree_joint2_slider,
                      ui->Degree_joint3_slider, ui->Degree_joint4_slider};
    for (int i = 0; i < 4; ++i)
        connect(sl[i], &QSlider::valueChanged, this, &MainWindow::onSliderChanged);

    // Tốc độ mặc định (rpm trên trục động cơ, ESP32 tự quy đổi)
    QLineEdit *sp[4] = {ui->Speed_joint1, ui->Speed_joint2,
                        ui->Speed_joint3, ui->Speed_joint4};
    for (int i = 0; i < 4; ++i) {
        sp[i]->setText("60");
        sp[i]->setToolTip("Tốc độ rpm (trục động cơ)");
    }
    ui->input_phi->setPlaceholderText("phi");

    connect(ui->Button_Move,   &QPushButton::clicked, this, &MainWindow::onMoveClicked);
    connect(ui->Button_Gohome, &QPushButton::clicked, this, &MainWindow::onHomeClicked);
    connect(ui->Button_send,   &QPushButton::clicked, this, &MainWindow::onSendClicked);
    connect(ui->Button_sethome, &QPushButton::clicked, this, &MainWindow::onSetHomeClicked);
    connect(ui->Button_start,  &QPushButton::clicked, this, &MainWindow::onStartClicked);
    connect(ui->Button_stop,   &QPushButton::clicked, this, &MainWindow::onStopClicked);
    connect(ui->Button_emergency, &QPushButton::clicked, this, &MainWindow::onEmergencyClicked);

    m_timer.setInterval(16);
    connect(&m_timer, &QTimer::timeout, this, &MainWindow::onTick);
    m_statusTimer.setInterval(1000);
    connect(&m_statusTimer, &QTimer::timeout, this, [this]() { refreshStatus(false); });

    onSliderChanged();   // đồng bộ ô nhập ban đầu
    applyJoints();
    setArmed(false);     // chưa START: khóa các nút chạy
}

MainWindow::~MainWindow()
{
    delete ui;
}

// ============================================================================
// Kết nối
// ============================================================================

void MainWindow::onConnectClicked()
{
    if (m_robot.isConnected()) {
        m_robot.disconnectPort();
        return;
    }

    refreshPorts();
    ui->Button_connect->setEnabled(false);
    ui->Button_connect->setText("CONNECTING...");
    m_robot.connectToPort(ui->Port->currentText(), ui->Baud->currentText().toInt());
}

// ============================================================================
// Điều khiển
// ============================================================================

// Kéo slider chỉ đổi ô nhập. Robot và hình 3D chỉ đổi khi bấm MOVE và ESP32 xác nhận.
void MainWindow::onSliderChanged()
{
    QSlider *sl[4] = {ui->Degree_joint1_slider, ui->Degree_joint2_slider,
                      ui->Degree_joint3_slider, ui->Degree_joint4_slider};
    QLineEdit *ed[4] = {ui->Degree_joint1, ui->Degree_joint2,
                        ui->Degree_joint3, ui->Degree_joint4};
    for (int i = 0; i < 4; ++i)
        ed[i]->setText(QString::number(sl[i]->value()));
}

// MOVE: gửi 4 khớp (góc/mm + rpm) cho ESP32. Quy đổi, giới hạn, chạy motor do ESP32 lo.
void MainWindow::onMoveClicked()
{
    if (!requireConnection())
        return;

    QLineEdit *ed[4] = {ui->Degree_joint1, ui->Degree_joint2,
                        ui->Degree_joint3, ui->Degree_joint4};
    QLineEdit *sp[4] = {ui->Speed_joint1, ui->Speed_joint2,
                        ui->Speed_joint3, ui->Speed_joint4};

    QJsonArray joints;
    for (int i = 0; i < 4; ++i) {
        bool okV = false, okR = false;
        const double value = ed[i]->text().toDouble(&okV);
        const double rpm = sp[i]->text().toDouble(&okR);
        if (!okV) {
            ui->statusbar->showMessage(QString("Giá trị J%1 không hợp lệ").arg(i + 1), 4000);
            return;
        }
        if (!okR || rpm <= 0) {
            ui->statusbar->showMessage(QString("Tốc độ J%1 không hợp lệ").arg(i + 1), 4000);
            return;
        }

        QJsonObject j;
        j["id"] = i + 1;
        j["value"] = value;
        j["rpm"] = rpm;
        joints.append(j);
    }

    QJsonObject params;
    params["joints"] = joints;

    ui->Button_Move->setEnabled(false);
    m_robot.send("move_joint", params, [this](const QJsonObject &r) {
        updateMotionEnabled();

        if (!r.value("ok").toBool()) {
            logError("MOVE", r);
            return;
        }

        showPose(r);
        ui->input_phi->clear();   // ESP32 không trả phi cho FK
        setJointTargets(r.value("q").toArray());
        ui->statusbar->showMessage("MOVE: ESP32 đã nhận lệnh", 3000);
    });
}

// GO HOME: ESP32 tìm Home (chạm Limit thì đảo chiều, chạm Home thì dừng)
void MainWindow::onHomeClicked()
{
    if (!requireConnection())
        return;

    if (!m_homePending.isEmpty()) {
        ui->statusbar->showMessage("Đang tìm Home", 3000);
        return;
    }

    QJsonObject params;
    params["id"] = "all";   // chiều + tốc độ tìm Home mặc định do ESP32 giữ

    m_robot.send("home", params, [this](const QJsonObject &r) {
        const QJsonArray results = r.value("results").toArray();
        m_homePending.clear();
        m_homeFailed = false;

        for (const QJsonValue &v : results) {
            const QJsonObject s = v.toObject();
            if (s.value("ok").toBool() && s.value("started").toBool())
                m_homePending.insert(s.value("id").toInt());
        }

        if (!r.value("ok").toBool())
            logError("GO HOME", r);

        if (m_homePending.isEmpty()) {
            updateMotionEnabled();
            return;
        }

        addMonitor("GO HOME: ESP32 đã bắt đầu tìm Home");
        ui->statusbar->showMessage("Đang tìm Home...", 0);
        updateMotionEnabled();
    });
}

// SETHOME: vị trí hiện tại của các khớp = 0 (cần xác nhận vì ghi vào driver)
void MainWindow::onSetHomeClicked()
{
    if (!requireConnection())
        return;

    const auto answer = QMessageBox::question(
        this, "SETHOME",
        "Đặt vị trí hiện tại của TẤT CẢ khớp làm gốc (0)?");
    if (answer != QMessageBox::Yes)
        return;

    QJsonObject params;
    params["id"] = "all";

    m_robot.send("set_zero", params, [this](const QJsonObject &r) {
        if (!r.value("ok").toBool()) {
            logError("SETHOME", r);
            return;
        }

        addMonitor("SETHOME: đã đặt vị trí hiện tại = 0");
        refreshPose();
    });
}

// START (bật/tắt): ESP32 mở / khóa các lệnh chạy. Nút chỉ đổi khi ESP32 xác nhận.
void MainWindow::onStartClicked(bool wantOn)
{
    // Nút tự lật khi bấm -> trả về trạng thái đã xác nhận
    {
        QSignalBlocker b(ui->Button_start);
        ui->Button_start->setChecked(m_armed);
    }

    if (!requireConnection())
        return;

    ui->Button_start->setEnabled(false);

    QJsonObject params;
    params["on"] = wantOn;

    m_robot.send("start", params, [this, wantOn](const QJsonObject &r) {
        ui->Button_start->setEnabled(true);

        if (r.contains("armed"))
            setArmed(r.value("armed").toBool());

        if (!r.value("ok").toBool()) {
            logError(wantOn ? "START" : "Tắt START", r);
            return;
        }

        addMonitor(wantOn ? "START: ESP32 đã mở khóa, được phép chạy"
                          : "START tắt: đã dừng servo và khóa lại");
        ui->statusbar->showMessage(wantOn ? "START: đã mở khóa" : "Đã khóa (STOP START)", 3000);
    }, 8000);
}

// STOP: dừng cả 4 servo có giảm tốc, vẫn giữ trạng thái START
void MainWindow::onStopClicked()
{
    if (!requireConnection())
        return;

    m_robot.send("stop", QJsonObject(), [this](const QJsonObject &r) {
        if (!r.value("ok").toBool()) {
            logError("STOP", r);
            return;
        }

        addMonitor("STOP: ESP32 đã dừng các servo");
        ui->statusbar->showMessage("STOP đã gửi", 3000);
    }, 4000);
}

// EMERGENCY: dừng khẩn cấp cả 4 servo VÀ khóa lại (phải START để chạy tiếp)
void MainWindow::onEmergencyClicked()
{
    if (!requireConnection())
        return;

    // Khóa giao diện ngay khi bấm (ESP32 cũng khóa trước khi gửi lệnh)
    setArmed(false);

    m_robot.send("estop", QJsonObject(), [this](const QJsonObject &r) {
        if (r.contains("armed"))
            setArmed(r.value("armed").toBool());

        if (!r.value("ok").toBool()) {
            logError("EMERGENCY STOP", r);
        } else {
            addMonitor("EMERGENCY STOP: ESP32 đã dừng khẩn cấp và khóa, bấm START để chạy lại");
            ui->statusbar->showMessage("EMERGENCY STOP đã gửi", 4000);
        }
        refreshStatus();
    }, 3000);
}

// SEND: gửi X, Y, Z, PHI + rpm. ESP32 giải IK, chọn nghiệm và chạy.
void MainWindow::onSendClicked()
{
    if (!requireConnection())
        return;

    bool okX = false, okY = false, okZ = false, okP = false;
    const double x = ui->input_x->text().toDouble(&okX);
    const double y = ui->input_y->text().toDouble(&okY);
    const double z = ui->input_z->text().toDouble(&okZ);
    const double phi = ui->input_phi->text().toDouble(&okP);
    if (!okX || !okY || !okZ || !okP) {
        ui->statusbar->showMessage("X, Y, Z, PHI phải là số", 4000);
        return;
    }

    QLineEdit *sp[4] = {ui->Speed_joint1, ui->Speed_joint2,
                        ui->Speed_joint3, ui->Speed_joint4};
    QJsonArray rpm;
    for (int i = 0; i < 4; ++i) {
        bool ok = false;
        const double v = sp[i]->text().toDouble(&ok);
        if (!ok || v <= 0) {
            ui->statusbar->showMessage(QString("Tốc độ J%1 không hợp lệ").arg(i + 1), 4000);
            return;
        }
        rpm.append(v);
    }

    QJsonObject params;
    params["x"] = x;
    params["y"] = y;
    params["z"] = z;
    params["phi"] = phi;
    params["rpm"] = rpm;

    ui->Button_send->setEnabled(false);
    m_robot.send("move_xyz", params, [this](const QJsonObject &r) {
        updateMotionEnabled();

        if (!r.value("ok").toBool()) {
            logError("SEND (XYZ)", r);
            return;
        }

        // Góc nghiệm IK + vị trí FK đều do ESP32 tính
        const QJsonArray q = r.value("q").toArray();
        showJointInputs(q);
        showPose(r);
        setJointTargets(q);
        ui->statusbar->showMessage("SEND: ESP32 đã nhận lệnh", 3000);
    });
}

void MainWindow::onRobotEvent(const QJsonObject &event)
{
    if (event.value("event").toString() != "home_done")
        return;

    const int id = event.value("id").toInt();
    const QString result = event.value("result").toString();
    const bool ok = event.value("ok").toBool();

    addMonitor(QString("J%1: tìm Home kết thúc - %2").arg(id).arg(result));

    if (!m_homePending.contains(id))
        return;

    m_homePending.remove(id);
    if (!ok)
        m_homeFailed = true;

    if (m_homePending.isEmpty()) {
        updateMotionEnabled();
        ui->statusbar->showMessage(m_homeFailed ? "Tìm Home kết thúc, có khớp lỗi (xem Monitor)"
                                                : "Tìm Home xong",
                                   6000);
    }
}

// ============================================================================
// Vẽ 3D: đuổi theo đích đã được ESP32 xác nhận
// ============================================================================

void MainWindow::onTick()
{
    const double step = kViewSpeed * (m_timer.interval() / 1000.0);
    bool done = true;
    for (int i = 0; i < 4; ++i) {
        const double d = m_tgt[i] - m_cur[i];
        if (qAbs(d) <= step) {
            m_cur[i] = m_tgt[i];
        } else {
            m_cur[i] += (d > 0 ? step : -step);
            done = false;
        }
    }
    applyJoints();
    if (done)
        m_timer.stop();
}

void MainWindow::applyJoints()
{
    m_scara->setJoints(m_cur[0], m_cur[1], m_cur[2], m_cur[3]);
}
