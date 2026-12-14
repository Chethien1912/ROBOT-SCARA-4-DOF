#pragma once

/* =====================================================
 * 1. KHUNG TRUYỀN 
 * ===================================================== */

#define EZSERVO_HEADER_1              0xAA
#define EZSERVO_HEADER_2              0xCC

#define EZSERVO_TAIL_1                0xAA
#define EZSERVO_TAIL_2                0xEE

// Byte phân cách, dùng cho byte stuffing
#define EZSERVO_STUFF_BYTE            0xAA

// Slave ID hợp lệ: 0 ~ 15
#define EZSERVO_SLAVE_ID_MAX          15


/* =====================================================
 * 2. FRAME TYPE 
 * ===================================================== */

#define EZSERVO_CMD_SERVO_ENABLE      0x2A  // Bật servo
#define EZSERVO_CMD_ALARM_RESET       0x2B  // Reset loi/alarm hien tai (manual tr. 18)
#define EZSERVO_CMD_GET_ALARM_TYPE    0x2E  // Doc loai alarm hien tai (manual tr. 18)
#define EZSERVO_CMD_MOVE_STOP         0x31  // Dừng motor co giam toc
#define EZSERVO_CMD_EMERGENCY_STOP    0x32  // Dung khan cap, KHONG giam toc (manual tr. 18)
#define EZSERVO_CMD_CLEAR_POSITION    0x56  // Đặt vị trí hiện tại = 0 (tr. 25) 
#define EZSERVO_CMD_MOVE_INC_POS      0x35  // Chạy tương đối
#define EZSERVO_CMD_MOVE_ABS_POS      0x34  // Chạy tuyệt đối
#define EZSERVO_CMD_GET_IO_INPUT      0x22    // Đọc trạng thái chân input (manual tr. 16)
#define EZSERVO_CMD_SET_IO_OUTPUT       0x20    // Bật/tắt ngõ ra User OUT (manual tr. 15)
#define EZSERVO_CMD_GET_IO_OUTPUT       0x23    // Đọc trạng thái ngõ ra (manual tr. 16)
#define EZSERVO_CMD_MOVE_ORIGIN         0x33    // Chạy về gốc theo parameter 17~24 (manual tr. 19)
#define EZSERVO_CMD_MOVE_TO_LIMIT       0x36    // Chay toi cam bien Limit (manual tr. 20)
#define EZSERVO_CMD_MOVE_VELOCITY       0x37    // Chay Jog theo toc do + chieu (FAS_MoveVelocity)
#define EZSERVO_CMD_GET_AXIS_STATUS     0x40    // Doc co trang thai truc (manual tr. 21)
#define EZSERVO_CMD_VELOCITY_OVERRIDE   0x3A    // Doi toc do chay khi dang chay (FAS_VelocityOverride, Comm. manual tr. 20)
#define EZSERVO_CMD_GET_ACTUAL_POS      0x53    // Doc vi tri thuc [pulse] (FAS_GetActualPos, Comm. manual tr. 25)

// FAS_VelocityOverride: toc do moi phai > 30 pps (Comm. manual tr. 20)
#define EZSERVO_VELOCITY_OVERRIDE_MIN_PPS  31

// 0x80 FAS_MoveSingleAxisAbsPosEx: chay tuyet doi voi thoi gian tang/giam toc
// TUY CHON [msec] (Comm. manual, bang Frame type, tr. 22)
#define EZSERVO_CMD_MOVE_ABS_POS_EX     0x80
#define EZSERVO_EX_FLAG_CUSTOM_ACC      0x0002  // Dung Custom Accel. Time
#define EZSERVO_EX_FLAG_CUSTOM_DEC      0x0004  // Dung Custom Decel. Time
#define EZSERVO_EX_TIME_MIN_MS          1
#define EZSERVO_EX_TIME_MAX_MS          9999

#define EZSERVO_LIMIT_DIR_MINUS         0       // Toi Limit-
#define EZSERVO_LIMIT_DIR_PLUS          1       // Toi Limit+

#define EZSERVO_JOG_DIR_MINUS           0       // Jog chieu am (-Jog)
#define EZSERVO_JOG_DIR_PLUS            1       // Jog chieu duong (+Jog)

#define EZSERVO_IN_LIMIT_PLUS           0x00000001
#define EZSERVO_IN_LIMIT_MINUS          0x00000002

#define EZSERVO_FLAG_ERROR_ALL          0x00000001  // FFLAG_ERRORALL - co it nhat 1 loi/alarm
#define EZSERVO_FLAG_HW_POS_LIMIT       0x00000002
#define EZSERVO_FLAG_HW_NEG_LIMIT       0x00000004
#define EZSERVO_FLAG_MOTIONING          0x08000000
#define EZSERVO_IN_ORIGIN               0x00000004
/* =====================================================
 * 3. THAM SỐ LỆNH
 * ===================================================== */

#define EZSERVO_SERVO_OFF             0x00
#define EZSERVO_SERVO_ON              0x01

// Loai Alarm doc duoc tu 0x2E GetAlarmType (manual tr. 18)
#define EZSERVO_ALARM_NONE             0
#define EZSERVO_ALARM_OVER_CURRENT     1
#define EZSERVO_ALARM_OVER_SPEED       2
#define EZSERVO_ALARM_STEP_OUT         3
#define EZSERVO_ALARM_OVER_LOAD        4
#define EZSERVO_ALARM_OVER_TEMP        5
#define EZSERVO_ALARM_BACK_EMF         6
#define EZSERVO_ALARM_MOTOR_CONNECT    7
#define EZSERVO_ALARM_ENCODER_CONNECT  8
#define EZSERVO_ALARM_MOTOR_POWER      9
#define EZSERVO_ALARM_INPOSITION       10
#define EZSERVO_ALARM_SYSTEM_HALT      11
#define EZSERVO_ALARM_ROM_DEVICE       12
#define EZSERVO_ALARM_POSITION_OVERFLOW 15


/* =====================================================
 * 4. COMMUNICATION STATUS (manual tr. 12)
 * ===================================================== */

#define EZSERVO_COMM_OK               0x00  // Giao tiếp bình thường
#define EZSERVO_COMM_FRAME_TYPE_ERR   0x80  // Frame type không nhận dạng được
#define EZSERVO_COMM_DATA_ERR         0x81  // Data ngoài phạm vi / lỗi ROM
#define EZSERVO_COMM_FRAME_ERR        0x82  // Frame nhận sai cấu trúc
#define EZSERVO_COMM_RUN_FAIL         0x85  // Lệnh chạy sai điều kiện
#define EZSERVO_COMM_RESET_FAIL       0x86  // Reset sai điều kiện
#define EZSERVO_COMM_SERVO_ON_ALARM   0x87  // Servo ON khi đang có alarm
#define EZSERVO_COMM_SERVO_ON_ESTOP   0x88  // Servo ON khi đang E-Stop
#define EZSERVO_COMM_SERVO_ON_INPUT   0x89  // ServoON đã gán cho chân input
#define EZSERVO_COMM_SERVO_OFF_FAIL   0x8A  // Servo OFF khi đang xử lý Servo ON
#define EZSERVO_COMM_CRC_ERR          0xAA  // Driver nhận sai CRC


/* =====================================================
 * 5. THAM SO (PARAMETER) & LUU ROM (manual Communication tr. 13-14)
 *
 * Chu y: day la MA LENH (frame type), con SO THAM SO (0~38)
 * la 1 byte DATA gui kem trong lenh 0x12 / 0x13, KHONG phai
 * frame type. Khong duoc nham lan 2 khai niem nay.
 * ===================================================== */

#define EZSERVO_CMD_SAVE_ALL_PARAMETERS  0x10  // Luu toan bo tham so tu RAM xuong ROM (0 byte gui)
#define EZSERVO_CMD_SET_PARAMETER        0x12  // Ghi 1 tham so vao RAM: 1 byte so + 4 byte gia tri
#define EZSERVO_CMD_GET_PARAMETER        0x13  // Doc 1 tham so tu RAM: gui 1 byte so, nhan 4 byte gia tri

/* So thu tu tham so (0~38) dung lam DATA cho lenh 0x12 / 0x13,
 * nhom tham so Origin Return (manual Text muc 10.2/10.3, tr. 95-99) */
#define EZSERVO_PARAM_ORG_SPEED          17  // [pps]   1~500,000      mac dinh 5,000
#define EZSERVO_PARAM_ORG_SEARCH_SPEED   18  // [pps]   1~50,000       mac dinh 1,000
#define EZSERVO_PARAM_ORG_ACC_DEC_TIME   19  // [msec]  1~9,999        mac dinh 50
#define EZSERVO_PARAM_ORG_METHOD         20  // 0~6                   mac dinh 0
#define EZSERVO_PARAM_ORG_DIR            21  // 0=CW, 1=CCW           mac dinh 0
#define EZSERVO_PARAM_ORG_OFFSET         22  // [pulse] -134,217,727~+134,217,727, mac dinh 0
#define EZSERVO_PARAM_ORG_POSITION_SET   23  // [pulse] -134,217,727~+134,217,727, mac dinh 0
#define EZSERVO_PARAM_ORG_SENSOR_LOGIC   24  // 0=0V(thap) 1=24V(cao)  mac dinh 0

/* Org Method = 0 : "Common Origin Operation" (manual Text muc 7.4.1, tr. 76).
 * Chay toi cam bien Origin bang Org Speed; neu cham Limit TRUOC khi
 * cham Origin thi driver TU DONG dao chieu va tim lai Origin (hanh vi
 * co san trong driver, khong can ESP32 dao chieu bang phan mem); sau do
 * do chinh xac canh cam bien Origin o Org Search Speed, roi chay them
 * Org Offset va dung, dat vi tri theo Org Position Set.
 * (Org Method 1/4/6 cung tu dao chieu nhung dung Z-pulse / Limit khac,
 *  xem manual Text muc 7.4.2 / 7.4.5 / 7.4.7; Method 2/3/5 KHONG tu
 *  dao chieu, chi dung khi can hanh vi khac.) */
#define EZSERVO_ORG_METHOD_COMMON        0

/* Co trang thai truc - GetAxisStatus 0x40 (manual Communication tr. 34,
 * muc 2.2.5 "Bit setup of Status Flag") */
#define EZSERVO_FLAG_SERVO_ON            0x00100000  // FFLAG_SERVOON
#define EZSERVO_FLAG_EMG_STOP            0x00010000  // FFLAG_EMGSTOP
#define EZSERVO_FLAG_ORIGIN_RETURNING    0x00040000  // FFLAG_ORIGINRETURNING - dang tim Home
#define EZSERVO_FLAG_ORIGIN_SENSOR       0x00800000  // FFLAG_ORIGINSENSOR - cam bien Origin dang ON
#define EZSERVO_FLAG_ORIGIN_RET_OK       0x02000000  // FFLAG_ORIGINRETOK - da tim Home xong