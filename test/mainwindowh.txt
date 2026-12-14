#ifndef MAINWINDOW_H
#define MAINWINDOW_H

#include <QJsonArray>
#include <QJsonObject>
#include <QMainWindow>
#include <QSet>
#include <QTimer>
#include <array>
#include <qpushbutton.h>
#include "robotclient.h"
#include "scaraview.h"
QT_BEGIN_NAMESPACE
namespace Ui {
class MainWindow;
}
QT_END_NAMESPACE

/*
 * MainWindow - giao diện. KHÔNG chứa logic robot: mọi nút chỉ gửi lệnh JSON
 * qua RobotClient, và chỉ đổi trạng thái hiển thị (LED servo, góc, X Y Z, 3D)
 * từ dữ liệu ESP32 trả về. LED servo phản ánh trạng thái đọc được, kể cả
 * khi lệnh bị từ chối; thiếu dữ liệu thì hiện chưa biết. Xem robotclient.h.
 */
class MainWindow : public QMainWindow
{
    Q_OBJECT
    friend class ServoSyncTest;

public:
    explicit MainWindow(QWidget *parent = nullptr);
    ~MainWindow() override;

private slots:
    void onConnectClicked();
    void onMoveClicked();
    void onHomeClicked();
    void onSetHomeClicked();
    void onStartClicked(bool wantOn);
    void onStopClicked();
    void onEmergencyClicked();
    void onSliderChanged();
    void onTick();
    void onSendClicked();
    void onRobotEvent(const QJsonObject &event);

private:
    // ---- Hiển thị ----
    void addMonitor(const QString &text);
    void setConnectionStatus(int status);
    void updateConnectUi(bool connected);
    void refreshPorts();
    void setServoUi(int index, bool on);     // trạng thái ĐÃ XÁC NHẬN
    void setServoUnknown(int index);
    void updateMotionEnabled();
    void setArmed(bool armed);               // trạng thái START do ESP32 xác nhận
    void setRelayStates(const QJsonArray &relays);
    void showPose(const QJsonObject &resp);  // X Y Z từ phản hồi ESP32
    void showJointInputs(const QJsonArray &q);
    void setJointTargets(const QJsonArray &q);
    void applyLimits(const QJsonObject &pingResp);
    void applyJoints();
    void logError(const QString &what, const QJsonObject &resp);

    // ---- Gửi lệnh ----
    void setupServoButton(int index);
    void setupRelayButton(int index);
    void onRelayClicked(int index, bool wantOn);
    void refreshRelays();
    void onServoClicked(int index, bool wantOn);
    bool requireConnection();
    void syncFromRobot();                    // đọc status + fk từ ESP32
    void refreshStatus(bool reportErrors = true);
    void refreshPose();

    Ui::MainWindow *ui;
    ScaraView *m_scara = nullptr;
    RobotClient m_robot;
    QTimer m_timer;
    QTimer m_statusTimer;
    bool m_statusPending = false;
    std::array<bool, 4> m_servoPending = {};
    std::array<quint64, 4> m_servoRevision = {};

    QPushButton *m_servoBtn[4] = {};
    QWidget *m_servoLed[4] = {};

    QPushButton *m_relayBtn[4] = {};
    bool m_armed = false;                    // đã START (ESP32 mới cho phép chạy)

    QSet<int> m_homePending;                 // các ID đang tìm Home
    bool m_homeFailed = false;

    // Giá trị VẼ 3D (đuổi theo đích đã được ESP32 xác nhận)
    double m_cur[4] = {0, 0, 0, 0};          // J1, J2, J4: độ | J3: mm
    double m_tgt[4] = {0, 0, 0, 0};
};

#endif // MAINWINDOW_H
