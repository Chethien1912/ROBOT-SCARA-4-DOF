#include "mainwindow.h"
#include <QJsonDocument>
#include <QSocketNotifier>
#include <QtTest>
#include <fcntl.h>
#include <memory>
#include <pty.h>
#include <unistd.h>

// Real RobotClient and MainWindow, connected to a fake ESP32 over a Linux PTY.
class FakeEsp32 : public QObject {
public:
    int fd = -1;
    QString port;
    QByteArray buffer;
    std::unique_ptr<QSocketNotifier> notifier;
    std::array<bool, 4> on = {};
    int statusRequests = 0;
    bool holdStatus = false, holdServo = false, rejectServoOnce = false;
    bool omitServoState = false;
    bool failStatusAggregate = false;
    int offlineId = 0;
    QJsonObject heldStatus, heldServo;

    FakeEsp32() {
        int slave;
        char name[128];
        if (openpty(&fd, &slave, name, nullptr, nullptr) != 0)
            qFatal("openpty failed");
        port = QString::fromLocal8Bit(name);
        close(slave);
        fcntl(fd, F_SETFL, O_NONBLOCK);
        notifier = std::make_unique<QSocketNotifier>(fd, QSocketNotifier::Read);
        connect(notifier.get(), &QSocketNotifier::activated, this, [this]() {
            char bytes[4096];
            ssize_t count;
            while ((count = read(fd, bytes, sizeof(bytes))) > 0)
                buffer.append(bytes, count);
            int nl;
            while ((nl = buffer.indexOf('\n')) >= 0) {
                auto line = buffer.left(nl).trimmed();
                buffer.remove(0, nl + 1);
                if (!line.isEmpty()) handle(QJsonDocument::fromJson(line).object());
            }
        });
    }
    ~FakeEsp32() override { notifier.reset(); close(fd); }
    void reply(const QJsonObject &r) {
        const auto bytes = QJsonDocument(r).toJson(QJsonDocument::Compact) + '\n';
        if (write(fd, bytes.data(), bytes.size()) != bytes.size())
            qFatal("PTY write failed");
    }
    void handle(const QJsonObject &q) {
        const auto cmd = q.value("cmd").toString();
        QJsonObject r{{"cmd", cmd}, {"seq", q.value("seq")}, {"ok", true}};
        if (cmd == "ping") {
            r["armed"] = false;
        } else if (cmd == "status") {
            ++statusRequests;
            QJsonArray results;
            for (int i = 0; i < 4; ++i) {
                QJsonObject s{{"id", i + 1}, {"ok", i + 1 != offlineId}};
                if (i + 1 != offlineId) s["servo_on"] = on[i];
                else s["error"] = "timeout";
                results.append(s);
            }
            r["results"] = results;
            r["ok"] = !failStatusAggregate;
            r["armed"] = false;
            if (holdStatus) { holdStatus = false; heldStatus = r; return; }
        } else if (cmd == "servo") {
            const int id = q.value("id").toInt();
            on[id - 1] = q.value("on").toBool();
            r["id"] = id;
            if (!omitServoState) r["servo_on"] = on[id - 1];
            if (rejectServoOnce) {
                rejectServoOnce = false;
                r["ok"] = false;
                r["error"] = "not_confirmed";
                r["servo_on"] = !on[id - 1];
            }
            if (holdServo) { holdServo = false; heldServo = r; return; }
        } else if (cmd == "fk") {
            r["q"] = QJsonArray{0, 0, 0, 0};
        } else if (cmd == "relay") {
            r["relays"] = QJsonArray{false, false, false, false};
        }
        reply(r);
    }
};

class ServoSyncTest : public QObject {
    Q_OBJECT
    std::unique_ptr<FakeEsp32> esp;
    std::unique_ptr<MainWindow> window;
private slots:
    void init() {
        esp = std::make_unique<FakeEsp32>();
        window = std::make_unique<MainWindow>();
        window->m_robot.connectToPort(esp->port, 115200);
        QTRY_VERIFY(window->m_robot.isConnected());
        QTRY_VERIFY(!window->m_robot.hasPendingRequests());
        window->m_statusTimer.stop();
    }
    void cleanup() {
        window->m_robot.disconnectPort();
        window.reset();
        esp.reset();
    }
    void onOffTracksConfirmedState() {
        auto *btn = window->m_servoBtn[0];
        QVERIFY(!btn->isChecked());
        btn->click();
        QVERIFY(!btn->isEnabled());
        QTRY_VERIFY(btn->isChecked() && btn->isEnabled());
        QTRY_VERIFY(!window->m_robot.hasPendingRequests());
        btn->click();
        QTRY_VERIFY(!btn->isChecked() && btn->isEnabled());
        QVERIFY(window->m_servoLed[0]->styleSheet().contains("white"));
    }
    void recoversAfterNotConfirmedWithoutSecondClick() {
        esp->rejectServoOnce = true;
        window->m_servoBtn[0]->click();
        QTRY_VERIFY(!window->m_robot.hasPendingRequests());
        QVERIFY(esp->on[0]);
        QVERIFY(window->m_servoBtn[0]->isChecked());
    }
    void externalChangesArePolled() {
        window->m_statusTimer.start();
        esp->on[0] = true;
        QTRY_VERIFY_WITH_TIMEOUT(window->m_servoBtn[0]->isChecked(), 3000);
        esp->on[0] = false;
        QTRY_VERIFY_WITH_TIMEOUT(!window->m_servoBtn[0]->isChecked(), 3000);
    }
    void staleStatusCannotOverwriteNewCommand() {
        esp->holdStatus = true;
        window->refreshStatus();
        QTRY_VERIFY(!esp->heldStatus.isEmpty()); // snapshot says OFF
        window->m_servoBtn[0]->click();
        QTRY_VERIFY(window->m_servoBtn[0]->isChecked()); // newer ACK says ON
        esp->reply(esp->heldStatus);
        QTRY_VERIFY(!window->m_statusPending);
        QVERIFY(window->m_servoBtn[0]->isChecked());
    }
    void pendingCommandKeepsAmberWhenOldStatusArrives() {
        esp->holdStatus = true;
        window->refreshStatus();
        QTRY_VERIFY(!esp->heldStatus.isEmpty());
        esp->holdServo = true;
        window->m_servoBtn[0]->click();
        QTRY_VERIFY(!esp->heldServo.isEmpty());
        esp->reply(esp->heldStatus);
        QTRY_VERIFY(!window->m_statusPending);
        QVERIFY(!window->m_servoBtn[0]->isEnabled());
        QVERIFY(window->m_servoLed[0]->styleSheet().contains("#ffc107"));
        esp->reply(esp->heldServo);
        QTRY_VERIFY(window->m_servoBtn[0]->isChecked());
    }
    void missingStateIsUnknownUntilReadback() {
        esp->omitServoState = true;
        esp->holdStatus = true; // hold readback after command response
        window->m_servoBtn[0]->click();
        QTRY_VERIFY(!esp->heldStatus.isEmpty());
        QVERIFY(window->m_servoLed[0]->styleSheet().contains("#bdbdbd"));
        esp->reply(esp->heldStatus);
        QTRY_VERIFY(window->m_servoBtn[0]->isChecked());
    }
    void partialFailurePreservesHealthyAxes() {
        esp->on[0] = true;
        esp->offlineId = 2;
        esp->failStatusAggregate = true;
        window->refreshStatus(false);
        QTRY_VERIFY(!window->m_robot.hasPendingRequests());
        QVERIFY(window->m_servoBtn[0]->isChecked());
        QVERIFY(window->m_servoLed[1]->styleSheet().contains("#bdbdbd"));
    }
    void timeoutDoesNotLeaveOldLedAndReadbackRecovers() {
        esp->holdServo = true;
        esp->holdStatus = true;
        window->m_servoBtn[0]->click();
        QTRY_VERIFY(!esp->heldServo.isEmpty());
        // Driver changed state, but its command reply was lost.
        QTRY_VERIFY_WITH_TIMEOUT(!esp->heldStatus.isEmpty(), 10000);
        QVERIFY(window->m_servoLed[0]->styleSheet().contains("#bdbdbd"));
        esp->reply(esp->heldStatus);
        QTRY_VERIFY(window->m_servoBtn[0]->isChecked());
    }
    void pollingDoesNotAccumulateRequests() {
        esp->holdStatus = true;
        window->refreshStatus(false);
        QTRY_VERIFY(!esp->heldStatus.isEmpty());
        const int count = esp->statusRequests;
        window->m_statusTimer.start();
        QTest::qWait(2200);
        QCOMPARE(esp->statusRequests, count);
        esp->reply(esp->heldStatus);
        QTRY_VERIFY(!window->m_statusPending);
    }
    void disconnectClearsPendingAndState() {
        esp->holdServo = true;
        window->m_servoBtn[0]->click();
        QTRY_VERIFY(!esp->heldServo.isEmpty());
        window->m_robot.disconnectPort();
        QVERIFY(!window->m_servoPending[0]);
        QVERIFY(!window->m_servoBtn[0]->isEnabled());
        QVERIFY(window->m_servoLed[0]->styleSheet().contains("#bdbdbd"));
        QVERIFY(!window->m_statusTimer.isActive());
        window->m_robot.connectToPort(esp->port, 115200);
        QTRY_VERIFY(window->m_robot.isConnected());
        QTRY_VERIFY(!window->m_robot.hasPendingRequests());
        QVERIFY(window->m_servoBtn[0]->isEnabled());
        QVERIFY(window->m_servoBtn[0]->isChecked());
    }
};
QTEST_MAIN(ServoSyncTest)
#include "servo_sync_test.moc"
