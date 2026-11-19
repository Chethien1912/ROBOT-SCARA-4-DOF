# ROBOT SCARA 4 DOF - ESP32 + Ezi-SERVO Plus-R + Qt6

Hệ thống điều khiển robot **SCARA 4 bậc tự do** (2 khớp quay + 1 khớp tịnh tiến + 1 khớp quay định hướng):

- **Firmware ESP32** (ESP-IDF v5.5.4, FreeRTOS) điều khiển **4 servo FASTECH Ezi-SERVO Plus-R** qua **RS485**.
- **Ứng dụng Qt6** (`GUI/SCARA-ROBOT`) làm giao diện điều khiển và giám sát, nói chuyện với ESP32 bằng **JSON qua cổng nối tiếp**.

Nguyên tắc thiết kế: **mọi logic robot nằm ở ESP32** (quy đổi tỷ số truyền, động học thuận/nghịch, giới hạn khớp, tìm Home, quy hoạch quỹ đạo). Qt chỉ gửi lệnh và hiển thị kết quả ESP32 trả về.

> Trạng thái dự án: đang phát triển và thử nghiệm trên robot thật. Xem mục [Hạn chế đã biết](#hạn-chế-đã-biết) trước khi chạy quỹ đạo.

---

## 1. Tổng quan phần cứng

| Thành phần | Chi tiết |
|---|---|
| Vi điều khiển | ESP32 (ESP-IDF v5.5.4) |
| Bus servo | RS485 qua `UART_NUM_2`, 115200 baud. TX = GPIO17, RX = GPIO16, DE/RE = GPIO13 |
| Servo | 4 driver Ezi-SERVO Plus-R, ID 1..4 (đặt bằng công tắc xoay trên driver) |
| Relay | 4 relay điều khiển trực tiếp bằng GPIO ESP32: GPIO14, 27, 26, 25 |
| Ngõ vào số | GPIO32, 33, 34, 35, 36, 39 |
| Cổng console / JSON | UART0 (USB), 115200 baud |

Quy ước khớp ↔ driver:

| Khớp | Driver | Loại | Đơn vị nhập |
|---|---|---|---|
| q1 | ID1 | quay (link 1) | độ |
| q2 | ID2 | quay (link 2) | độ |
| q3 | ID3 | tịnh tiến (vít me 20 mm/vòng) | mm |
| q4 | ID4 | quay định hướng đầu công tác | độ |

- Servo 1 và servo 2 **ngược dấu** so với quy ước tay: `servo = hand × {-1, -1, +1, +1}`.
- Servo 2 phụ thuộc link 1: **góc gửi servo 2 = q1 + q2** (đã nhân dấu).
- Xung/vòng = 10000 (phải trùng parameter 0 trên driver). Tỷ số truyền từng khớp đặt trong `main/main.c` (`GEAR_RATIO_Q1..Q4`).

Hình học robot (mm), dùng chung cho FK/IK (`main/main.c`):

```
L0 = 274 (đế → khớp 1)   L1 = 210   L2 = 175   L3 = 47   K = 76
```

Giới hạn khớp (`components/inverse_kinematic/include/robot_ik.h`):

```
q1, q2 : -130° .. +130°
q3     : -151 mm .. 0 mm
q4     : -180° .. +180°
```

Vị trí **Home** (q1 = q2 = q3 = q4 = 0) ứng với `X = 385, Y = 0, Z = 151, Phi = 0`. Đây cũng là **điểm kỳ dị** (q2 = 0, tay duỗi thẳng) của cơ cấu hai khớp quay.

---

## 2. Kiến trúc hệ thống

```
┌──────────────────────┐   JSON, 1 dòng / lệnh    ┌──────────────────────────────────────┐
│  Qt6 GUI (PC)        │  (QSerialPort, 115200)   │  ESP32 firmware                      │
│  MainWindow          │ ───────────────────────► │  main.c: lệnh text + robot logic     │
│  RobotClient         │ ◄─────────────────────── │  json_api.c: bảng lệnh JSON          │
│  ScaraView (3D)      │  phản hồi + sự kiện      │  traj_exec.c: chạy quỹ đạo (task)    │
└──────────────────────┘                          └─────────────┬────────────────────────┘
                                                                │ RS485 (frame Ezi-SERVO)
                                                   ┌────────────▼────────────┐
                                                   │ Servo ID1  ID2  ID3  ID4│
                                                   └─────────────────────────┘
```

Luồng một lệnh: `Qt button → RobotClient::send(JSON) → ESP32 read_line → json_api_handle_line → cmd_* / robot_* trong main.c (cùng logic với lệnh text) → ezservo_* → RS485 → driver`.

Lệnh text (`O R A S X Z J F K Q ...` gõ trên monitor) và lệnh JSON **dùng chung một logic**, không viết lại.

---

## 3. Cấu trúc thư mục

```
DRIVER_SERVO_CODE/
├── CMakeLists.txt                 # Project ESP-IDF
├── sdkconfig                      # Cấu hình ESP-IDF
├── main/                          # Ứng dụng firmware
│   ├── main.c                     # Khởi tạo, bảng lệnh text, FK/IK/Home/jog, relay, an toàn
│   ├── robot_ctrl.h               # Các hàm robot dùng chung (main.c → json_api.c, traj_exec.c)
│   ├── json_api.c / .h            # Giao thức JSON giữa Qt và ESP32 (bảng lệnh + sự kiện)
│   ├── traj_exec.c / .h           # Thực thi quỹ đạo bậc 5: kiểm tra trước, task, state machine
│   └── test_host/                 # Test traj_exec.c trên máy tính (driver giả, đồng hồ ảo)
├── components/
│   ├── rs485_bus/                 # Điều khiển UART RS485 (DE/RE, gửi/nhận)
│   ├── ezservo_protocol/          # Giao thức Ezi-SERVO: frame, CRC, lệnh chuyển động,
│   │                              #   parameter, trạng thái, servo ON/OFF, transport có mutex
│   ├── foward_kinematic/          # Động học thuận (robot_fk)
│   ├── inverse_kinematic/         # Động học nghịch (robot_ik), giới hạn khớp
│   └── trajectory/                # Toán quỹ đạo bậc 5 + kiểm tra (không phụ thuộc phần cứng)
│       └── test_host/             # Test toán trên máy tính (gcc, không cần ESP-IDF)
├── GUI/SCARA-ROBOT/               # Ứng dụng Qt6
│   ├── main.cpp                   # Khởi động ứng dụng
│   ├── mainwindow.cpp/.h/.ui      # Giao diện chính (stackedWidget: Home, View, Warning, Setting)
│   ├── robotclient.cpp/.h         # Giao tiếp JSON qua cổng nối tiếp (seq, timeout, sự kiện, log)
│   ├── scaraview.cpp/.h           # Mô hình robot 3D (Qt3D) cập nhật theo q1..q4
│   ├── scara_kin.h                # Hằng số hình học/giới hạn chỉ để VẼ 3D và đặt khoảng slider
│   ├── dialog.cpp/.h/.ui          # Hộp thoại phụ
│   ├── Resources.qrc + *.png      # Icon, logo, ảnh
│   └── tests/                     # Test hồi quy Qt (giả ESP32 qua pseudo-terminal)
├── tests/test_servo_confirm.py    # Test hàm xác nhận trạng thái servo (firmware) với driver giả
└── test/                          # Kịch bản lệnh text dùng để thử nghiệm (Demo1..4, Test_donghoc...)
```

### Các component firmware

| Component | Vai trò |
|---|---|
| `rs485_bus` | Khởi tạo UART2, điều khiển chân DE/RE, ghi/đọc có timeout. |
| `ezservo_protocol` | Gom/tách frame (header, CRC, tail), các lệnh: servo ON/OFF, `0x34` PositionAbs, `0x3A` VelocityOverride, `0x31/0x32` stop/E-stop, `0x40` AxisStatus, `0x53` GetActualPos, đọc/ghi parameter. Giao dịch RS485 được bảo vệ bằng mutex. |
| `foward_kinematic` / `inverse_kinematic` | FK/IK của SCARA 4 trục, tối đa hai nhánh nghiệm, kiểm tra giới hạn khớp. |
| `trajectory` | Đa thức bậc 5, đoạn thẳng Cartesian, đoạn nội suy khớp, IK bám nhánh liên tục, quy đổi khớp → trục servo → pulse, kiểm tra toàn đoạn. |

---

## 4. Chức năng firmware

### 4.1 Lệnh text (gõ trên monitor, `H` để xem menu)

| Nhóm | Lệnh |
|---|---|
| Servo | `O <id> ON/OFF` (servo), `S` (dừng giảm tốc), `X` (dừng khẩn cấp), `E` (reset alarm) |
| Chuyển động theo ID | `R`, `A`, `J` (jog), `Z` (đặt vị trí hiện tại = 0), `N` (tìm Home) |
| Nhiều trục | `G <id> <góc> <rpm> ...`, `F <id> <giá trị> <rpm> ...` (động học thuận, tuyệt đối) |
| Động học nghịch | `K <x> <y> <z> <phi> <rpm1..4>` |
| Về 0 | `GH [rpm]`: chạy tuyệt đối cả 4 khớp về 0 (dùng sau khi đặt Home) |
| Quỹ đạo | `Q <x1> <y1> <z1> <phi1> <x2> <y2> <z2> <phi2> <T1> <T2>`, `Q C ...` (chỉ kiểm tra), `Q ?` (trạng thái), `Q LOG` (nhật ký) |
| Relay | `P <1..4\|ALL> ON/OFF` |

### 4.2 Giao thức JSON (Qt ↔ ESP32)

Mỗi yêu cầu/phản hồi là **một dòng JSON** kết thúc bằng `\n`. Yêu cầu có thể kèm `"seq"` để khớp phản hồi. Các dòng không bắt đầu bằng `{` là log của ESP32 (hiển thị trong Monitor).

Các lệnh: `ping`, `start`, `servo`, `move_joint`, `move_xyz`, `stop`, `estop`, `home`, `jog`, `set_zero`, `alarm_reset`, `relay`, `io_input`, `status`, `fk`, `go_home`, `traj_start`, `traj_status`. Chi tiết tham số và mã lỗi nằm ở đầu file `main/json_api.c`.

Cổng an toàn: chưa gửi `start` thì mọi lệnh chuyển động bị từ chối (`not_started`). `estop` dừng khẩn cấp và khóa lại cho đến khi `start` lại.

### 4.3 Quy hoạch quỹ đạo Cartesian bậc 5

Quy trình: `vị trí thực → P1 (T1) → dừng → P2 (T2) → dừng`. Công thức dùng chung cho x, y, z, phi:

```
s(u)   = 10u³ − 15u⁴ + 6u⁵          u = t / T
P(t)   = P0 + s(t)·(P1 − P0)
```

Chuỗi biến đổi: `Cartesian → IK (bám nhánh) → khớp → trục servo (nhân dấu, servo2 = q1+q2) → pulse → vận tốc pulse → driver`.

**Kiểm tra trước khi chạy** (`Q C` chỉ kiểm tra, không gửi lệnh chuyển động): lấy mẫu toàn đoạn, kiểm tra nghiệm IK, giới hạn khớp, nhánh nghiệm, điểm kỳ dị, bước nhảy khớp, giới hạn pulse, tốc độ và gia tốc theo parameter thật của driver (Axis Max Speed, Acc/Dec Time), số lần đảo chiều, và chu kỳ cần thiết theo thời gian bus RS485 đo được. Khi quá nhanh, firmware **gợi ý T tối thiểu nhưng không tự đổi T của người dùng**.

**Thực thi** (`traj_exec.c`, task riêng): mỗi chặng đơn điệu gửi `0x34` một lần, sau đó mỗi chu kỳ đọc vị trí thực `0x53` và gửi `0x3A` theo vận tốc tham chiếu cộng bù sai số. Có máy trạng thái từng trục (`IDLE / STARTING / RUNNING / ARRIVED`), phát hiện motor dừng sớm, xử lý driver từ chối `0x85`, giám sát sai số bám từng trục và sai số Cartesian (FK từ encoder), dừng khi alarm/limit/mất kết nối/trễ chu kỳ. Hoàn thành chỉ khi vị trí thực đến đích và motor không còn MOTIONING.

**Thoát điểm kỳ dị (Home)**: nếu robot đang ở gần q2 = 0 thì đoạn "hiện tại → P1" được thay bằng nội suy bậc 5 trong không gian khớp, sau đó mới chạy đoạn thẳng Cartesian. Kiểm tra kỳ dị không bị tắt: đoạn khớp chỉ được kỳ dị ở đầu đoạn và phải kết thúc ở cấu hình không kỳ dị.

**Nhật ký chẩn đoán**: không in trong lúc chạy (tránh làm trễ RS485). Sau khi chạy xong in tổng kết và các sự kiện (driver từ chối, motor dừng sớm...). `Q LOG` in thêm CSV từng chu kỳ (`ref`, `act`, `cmd` mỗi trục và sai số Cartesian).

---

## 5. Ứng dụng Qt6

- **Kết nối**: chọn cổng và baud (mặc định 115200), bắt tay bằng `ping`; giới hạn khớp do ESP32 gửi lại.
- **Điều khiển**: Start / Stop / Emergency / Reset, bật tắt servo (LED phản ánh trạng thái đọc thật từ driver), jog theo hướng, đặt Home, về Home, di chuyển theo khớp (slider) hoặc theo XYZ (`move_xyz`), relay 1..4.
- **Hiển thị**: mô hình 3D robot (`ScaraView`, Qt3D) cập nhật theo q1..q4, vị trí X Y Z, Monitor (log ESP32 và lưu lượng JSON).
- **Không có logic robot** trong Qt: nút chỉ gửi JSON, màn hình chỉ hiển thị dữ liệu ESP32 trả về.

---

## 6. Build và chạy

### Firmware (ESP-IDF v5.5.4)

```bash
source ~/.espressif/v5.5.4/esp-idf/export.sh
idf.py build
idf.py -p /dev/ttyUSB0 -b 115200 flash monitor
```

Trước khi nối robot: kiểm tra ID driver (1..4), parameter 0 (xung/vòng) = 10000, nối RS485 đúng chân và chạy thử ở tốc độ thấp.

### Ứng dụng Qt6

Yêu cầu Qt ≥ 6.5 với các module `Core Widgets SerialPort 3DCore 3DRender 3DInput 3DExtras`.

```bash
cmake -S GUI/SCARA-ROBOT -B build-gui
cmake --build build-gui --parallel
./build-gui/SCARA-ROBOT
```

(Có thể mở `GUI/SCARA-ROBOT/CMakeLists.txt` bằng Qt Creator.)

---

## 7. Kiểm thử

Các test dưới đây **chỉ kiểm tra logic** với driver/đồng hồ giả, không thay thế thử trên robot thật.

```bash
# Toán quỹ đạo (gcc, không cần ESP-IDF)
components/trajectory/test_host/run.sh

# Executor quỹ đạo: state machine, từ chối 0x85, motor dừng sớm, thoát Home...
main/test_host/run.sh

# Hàm xác nhận trạng thái servo (firmware) với driver giả
python3 tests/test_servo_confirm.py

# Test hồi quy Qt (giả ESP32 qua pseudo-terminal, Linux)
cmake -S GUI/SCARA-ROBOT/tests -B /tmp/scara-servo-tests
cmake --build /tmp/scara-servo-tests --parallel 2
ctest --test-dir /tmp/scara-servo-tests --output-on-failure
```

Thư mục `test/` chứa các kịch bản lệnh text để dán vào monitor khi thử chức năng, động học và demo.

---

## 8. Hạn chế đã biết

- **Quỹ đạo chưa được xác minh đầy đủ trên phần cứng.** Cơ chế `0x34 + 0x3A` chỉ điều khiển tốc độ, driver tự tăng/giảm tốc theo Acc/Dec Time, bốn servo nhận lệnh tuần tự qua RS485. Không có bằng chứng về đồng bộ chính xác giữa các trục. Các hằng an toàn (`TRAJ_FEEDBACK_KP`, `TRAJ_TRACK_ABORT`, `TRAJ_CART_ABORT_MM`...) trong `traj_exec.h` là giá trị bảo thủ chưa chỉnh trên robot thật.
- Khi chạy thật với tốc độ đỉnh lớn của ID1, đã quan sát ID1 bám chậm hơn lệnh và quỹ đạo bị dừng bởi giới hạn sai số. Nguyên nhân chưa xác định; nên bắt đầu với T lớn và dùng `Q LOG` để phân tích.
- Lỗi `0x85` (driver từ chối `0x3A`) từng xảy ra ngay sau `0x34`; manual không nêu điều kiện từ chối. Firmware hiện chờ một khoảng theo Axis Acc Time trước khi override, hiệu quả đang theo dõi thêm.
- Ứng dụng Qt chưa có nút cho `traj_start` / `go_home` (firmware đã có lệnh JSON tương ứng).
- `GUI/SCARA-ROBOT/scara_kin.h` chỉ dùng để vẽ 3D và đặt khoảng slider; một số hằng (ví dụ `l3`, `k`, `q3Min`) có thể chưa trùng giá trị của firmware (`L3 = 47`, `K = 76`, `q3 ∈ [-151, 0]`). Khi kết nối, giới hạn khớp của ESP32 ghi đè phần giới hạn.
- Dự án không có repo git trước đây; tài liệu hãng (PDF manual Ezi-SERVO Plus-R) không đưa vào repo vì bản quyền, hãy tải từ trang chủ FASTECH.

---

## 9. Tài liệu tham khảo

- FASTECH, *Ezi-SERVO Plus-R* — User Manual (Text), Communication Function, User Program (GUI), Position Table (ver4).
