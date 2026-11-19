Servo state regression tests run the actual MainWindow and RobotClient over a
Linux pseudo-terminal with a fake ESP32. No physical serial port is used.

```sh
cmake -S GUI/SCARA-ROBOT/tests -B /tmp/scara-servo-tests
cmake --build /tmp/scara-servo-tests --parallel 2
ctest --test-dir /tmp/scara-servo-tests --output-on-failure
python3 tests/test_servo_confirm.py
```

Requires the application's Qt modules, Qt Test, and Linux PTY support. CTest uses
the offscreen Qt platform. Tests cover ON/OFF, delayed confirmation recovery,
external changes, stale responses, pending indication, missing state, partial
driver failure, command timeout, bounded polling, and disconnect/reconnect.

The Python test compiles the production firmware confirmation function against
a simulated driver and clock at 1 ms and 10 ms tick periods. It covers delayed
ON/OFF, mismatched state, read failures, recovery, and tick wraparound.

These checks do not establish real driver switching latency or RS485 reliability.
Hardware verification requires the rebuilt firmware and Qt application together.
