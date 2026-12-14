/* ============================================================================
 * DIEU KHIEN 4 SERVO Ezi-SERVO Plus-R QUA RS485 (ESP32, ESP-IDF)
 *
 * MUC LUC (tim theo so de nhay nhanh khi debug)
 *   [1]  INCLUDE
 *   [2]  CAU HINH            - ID servo, timeout, xung/vong, hinh hoc, ty so
 * truyen [3]  BIEN TOAN CUC [4]  KIEU DU LIEU        - cmd_handler_t,
 * cmd_entry_t [5]  TIEN ICH            - log_result, parse_target/float/hex [6]
 * DOI DON VI          - servo_convert (goc,rpm -> pulse,pps), servo_move [7]
 * LENH CO BAN         - O R A S X Z I [8]  TUAN TRA LIMIT      - L
 * (patrol_task, cmd_limit) [9]  IO OUTPUT           - Y U   ([9b] RELAY ESP32 -
 * P) [10] VE GOC              - N   ([10b] JOG - J) [11] DONG HOC THUAN      -
 * F (quy doi ty so truyen, chay tuyet doi, in X Y Z) [11b] DONG HOC NGHICH    -
 * K (x y z phi -> 4 goc, chon nghiem gan nhat, chay) [12] ALARM               -
 * E [13] LENH THO            - T [14] BANG LENH           - s_commands[] [15]
 * MENU                - print_menu [16] LENH NHOM           - G [17] XU LY DONG
 * LENH     - find_command, handle_command [18] DOC DONG TU MONITOR - read_line
 *   [16b] VE GOC 0           - GH [rpm]
 *   [19] app_main
 *
 * LUONG CHAY CHUNG:
 *   app_main -> read_line -> handle_command -> (H / X / G / F / bang lenh)
 *            -> handler -> ezservo_* (component ezservo_protocol) -> RS485
 * ============================================================================
 */

/* ============================================================================
 * [1] INCLUDE
 * ============================================================================
 */

#include <ctype.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/gpio.h"
#include "driver/uart.h"
#include "driver/uart_vfs.h"
#include "esp_err.h"
#include "esp_log.h"

#include "ezservo_protocol.h"
#include "robot_fk.h"
#include "robot_ik.h"
#include "rs485_bus.h"
#include "traj_exec.h"

static const char *TAG = "MAIN";

/* ============================================================================
 * [2] CAU HINH  (sua thong so phan cung / co khi o day)
 * ============================================================================
 */

/* ---- 2.1 Servo & giao tiep ---- */

// Danh sach ID cua 4 driver (dat bang cong tac xoay tren driver).
// ID1=q1, ID2=q2, ID3=q3 (tinh tien), ID4=q4. Dung cho "ALL", X, F.
#define SERVO_COUNT 4
#define SERVO_TIMEOUT_MS 200
static const uint8_t s_servo_ids[SERVO_COUNT] = {1, 2, 3, 4};

#define SERVO_PULSE_PER_REV                                                    \
  10000 // Phai trung voi tham so 0 tren driver (xem trong GUI)// mặc định là 9:
        // 10000 xung/vòng
#define SERVO_MAX_SPEED_PPS 500000 // Gioi han toc do (manual tr. 31)
#define SERVO_MAX_PULSE 134217727  // Gioi han vi tri [pulse] (manual tr. 31)

/* ---- 2.2 Dong lenh nhap tu monitor ---- */

#define CMD_LINE_MAX 512  // Do dai toi da 1 dong lenh monitor
#define CMD_MAX_TOKENS 80 // SEQ: 3 + 4 so/diem, toi da 15 diem

/* ---- 2.3 Tim Home (lenh N) ---- */

#define LIMIT_POLL_MS 50    // Chu ky doc IO input trong home_task
#define LIMIT_LEAVE_MS 5000 // Qua thoi gian nay ma chua roi Limit -> bao loi

// Toc do mac dinh tung khop cho lenh GH (rpm tren truc dong co).
static const float s_home_default_rpm[SERVO_COUNT] = {60.0f, 60.0f, 60.0f,
                                                      60.0f};

/* ---- 2.4 Hinh hoc tay may (mm), dung cho dong hoc thuan ---- */

/* Thong so hinh hoc tay may cho dong hoc thuan (mm), dung chung voi
 * component foward_kinematic. */
#define ROBOT_L0_MM 290.0
#define ROBOT_L1_MM 210.0
#define ROBOT_L2_MM 175.0
#define ROBOT_L3_MM 52.0
#define ROBOT_K_MM 72.5

/* ---- 2.5 Ty so truyen ---- */

/* Ty so truyen dong co -> truc ra cua tung khop (dong co phai quay bay
 * nhieu lan de truc ra di 1 don vi). ID1=q1, ID2=q2, ID3=q3, ID4=q4. */
#define GEAR_RATIO_Q1 120
#define GEAR_RATIO_Q2 19.8
#define GEAR_RATIO_Q3 2.5 // Khop tinh tien (qua vitme)
#define GEAR_RATIO_Q4 4.5

// Khop tinh tien (ID3): 1 vong truc vitme (truc ra) di duoc bao nhieu mm
#define Q3_MM_PER_REV 20.0

// Mang ty so truyen theo chi so khop (idx0=q1 ... idx3=q4)
static const double s_gear_ratio[SERVO_COUNT] = {GEAR_RATIO_Q1, GEAR_RATIO_Q2,
                                                 GEAR_RATIO_Q3, GEAR_RATIO_Q4};

/* ---- 2.6 Dau cua cong thuc TINH VI TRI (dong hoc thuan) ---- */

/* Dau khi dua vao CONG THUC TINH VI TRI (dong hoc thuan): chieu duong cua
 * servo ID1, ID2 nguoc voi chieu duong quy dinh khi tinh tay -> dao dau
 * q1, q2 truoc khi tinh. KHONG anh huong goc gui xuong servo. */
#define FK_SIGN_Q1 (-1.0)
#define FK_SIGN_Q2 (-1.0)
#define FK_SIGN_Q3 (1.0)
#define FK_SIGN_Q4 (1.0)
static const double s_servo_sign[SERVO_COUNT] = {FK_SIGN_Q1, FK_SIGN_Q2,
                                                 FK_SIGN_Q3, FK_SIGN_Q4};
// Cau hinh chieu dai khau truyen vao robot_fk_calculate()
static const robot_fk_config_t s_robot_fk_config = {
    .l0 = ROBOT_L0_MM,
    .l1 = ROBOT_L1_MM,
    .l2 = ROBOT_L2_MM,
    .l3 = ROBOT_L3_MM,
    .k = ROBOT_K_MM,
};

// Cau hinh chieu dai khau truyen vao robot_ik_calculate() (cung thong so voi
// FK)
static const robot_ik_config_t s_robot_ik_config = {
    .l0 = ROBOT_L0_MM,
    .l1 = ROBOT_L1_MM,
    .l2 = ROBOT_L2_MM,
    .l3 = ROBOT_L3_MM,
    .k = ROBOT_K_MM,
};
/* ---- Cấu hình chân IO ---- */
#define RELAY_1 GPIO_NUM_14
#define RELAY_2 GPIO_NUM_27
#define RELAY_3 GPIO_NUM_26
#define RELAY_4 GPIO_NUM_25

#define RELAY_COUNT 4
// Muc logic de relay DONG (ON): 1 = HIGH kich, 0 = LOW kich.
// Doi theo module relay dang dung (nhieu module relay kich muc THAP).
#define RELAY_ACTIVE_LEVEL 1

#define INPUT_1 GPIO_NUM_32
#define INPUT_2 GPIO_NUM_33
#define INPUT_3 GPIO_NUM_34
#define INPUT_4 GPIO_NUM_35
#define INPUT_5 GPIO_NUM_36
#define INPUT_6 GPIO_NUM_39
/* ============================================================================
 * [3] BIEN TOAN CUC
 * ============================================================================
 */

// Chan GPIO cua 4 relay (relay 1~4 = chi so 0~3) va trang thai ON/OFF hien tai
static const gpio_num_t s_relay_pins[RELAY_COUNT] = {RELAY_1, RELAY_2, RELAY_3,
                                                     RELAY_4};
static bool s_relay_on[RELAY_COUNT] = {false};

// Trang thai khop O TRUC RA (q1,q2,q4: do; q3: mm) dung de tinh FK.
// Chi duoc ghi boi joint_state_store() sau khi lenh F chay thanh cong.
static robot_joint_state_t s_joint = {0};

// true = patrol_task dang chay. S / X dat ve false de dung tuan tra.
static volatile bool s_home_run[EZSERVO_SLAVE_ID_MAX + 1];

/* ============================================================================
 * [4] KIEU DU LIEU CHO BANG LENH
 *
 * Moi lenh co dang: <LENH> <ID|ALL> <tham so...>
 * Them lenh moi = them 1 handler + 1 dong trong s_commands (muc [14]).
 * ============================================================================
 */

// Handler cua 1 lenh. argv chi chua cac tham so phia sau ID.
typedef esp_err_t (*cmd_handler_t)(uint8_t id, int argc, char **argv);

typedef struct {
  const char *name; // Ten lenh go tren monitor
  int min_args;     // So tham so toi thieu sau ID
  int max_args;     // So tham so toi da sau ID
  cmd_handler_t handler;
  const char *title; // Ten hien trong log
  const char *usage; // Cu phap
} cmd_entry_t;

/* ============================================================================
 * [5] TIEN ICH
 * ============================================================================
 */

/*
 * log_result: in ket qua 1 lenh ra log.
 *   ESP_OK -> ESP_LOGI "thanh cong", nguoc lai ESP_LOGE kem ten loi.
 *   Debug: neu thay "that bai: ESP_FAIL" thi nguyen nhan that (ma 0x8x cua
 *   driver) nam o dong log cua ezservo_transact, khong nam o day.
 */
static void log_result(const char *title, uint8_t id, esp_err_t ret) {
  if (ret == ESP_OK) {
    ESP_LOGI(TAG, "ID %u: %s thanh cong", id, title);
  } else {
    ESP_LOGE(TAG, "ID %u: %s that bai: %s", id, title, esp_err_to_name(ret));
  }
}
/*
 * parse_target: doc tham so ID tu dong lenh.
 *   "ALL"      -> *all = true
 *   so 0 ~ 15  -> *id = so do, *all = false
 *   khac       -> tra false
 */
static bool parse_target(const char *text, uint8_t *id, bool *all) {
  if (strcasecmp(text, "ALL") == 0) {
    *all = true;
    return true;
  }

  char *end;
  long value = strtol(text, &end, 10);

  if (end == text || *end != '\0' || value < 0 ||
      value > EZSERVO_SLAVE_ID_MAX) {
    return false;
  }

  *id = (uint8_t)value;
  *all = false;
  return true;
}

// parse_float: doc so thuc (goc, rpm, mm). Tra false neu co ky tu thua.
static bool parse_float(const char *text, float *value) {
  char *end;
  *value = strtof(text, &end);

  return end != text && *end == '\0';
}

// parse_hex_byte: doc 1 byte hex, vd "2A" hoac "0x2A" (dung cho lenh T)
static bool parse_hex_byte(const char *text, uint8_t *value) {
  char *end;
  unsigned long v = strtoul(text, &end, 16);

  if (end == text || *end != '\0' || v > 0xFF) {
    return false;
  }

  *value = (uint8_t)v;
  return true;
}

/* ============================================================================
 * [6] DOI DON VI: GOC / RPM  ->  PULSE / PPS
 * ============================================================================
 */

/*
 * servo_convert: doi goc (do) va toc do (rpm) sang pulse va pps cho driver.
 *   pulse = goc * SERVO_PULSE_PER_REV / 360
 *   pps   = rpm * SERVO_PULSE_PER_REV / 60
 *   absolute = true : cho phep pulse = 0 (ve goc 0)
 *   absolute = false: pulse < 1 la vo nghia -> bao loi
 * Tra ESP_ERR_INVALID_ARG neu vuot gioi han (manual tr. 31).
 * Debug: neu quay sai goc, kiem tra SERVO_PULSE_PER_REV co trung param 0.
 */
static esp_err_t servo_convert(uint8_t id, float angle_deg, float speed_rpm,
                               bool absolute, int32_t *pulse, uint32_t *pps) {
  double p = (double)angle_deg * SERVO_PULSE_PER_REV / 360.0;
  double v = (double)speed_rpm * SERVO_PULSE_PER_REV / 60.0;

  // Chay tuong doi 0 pulse la vo nghia, chay tuyet doi ve 0 thi hop le
  if (fabs(p) > SERVO_MAX_PULSE || (!absolute && fabs(p) < 1.0)) {
    ESP_LOGE(TAG, "ID %u: goc %.2f ngoai pham vi", id, angle_deg);
    return ESP_ERR_INVALID_ARG;
  }

  if (v < 1.0 || v > SERVO_MAX_SPEED_PPS) {
    ESP_LOGE(TAG, "ID %u: toc do %.2f rpm ngoai pham vi (toi da %.0f rpm)", id,
             speed_rpm, SERVO_MAX_SPEED_PPS * 60.0 / SERVO_PULSE_PER_REV);
    return ESP_ERR_INVALID_ARG;
  }

  *pulse = (int32_t)lround(p);
  *pps = (uint32_t)lround(v);

  return ESP_OK;
}

/*
 * servo_move: quay 1 servo theo goc (do) va toc do (rpm).
 *   absolute = true  -> ezservo_move_abs_pos (0x34)
 *   absolute = false -> ezservo_move_inc_pos (0x35)
 * Goi boi: cmd_move (lenh R, A).
 */
static esp_err_t servo_move(uint8_t id, float angle_deg, float speed_rpm,
                            bool absolute) {
  int32_t pulse;
  uint32_t pps;

  esp_err_t err =
      servo_convert(id, angle_deg, speed_rpm, absolute, &pulse, &pps);

  if (err != ESP_OK) {
    return err;
  }

  ESP_LOGI(TAG, "ID %u: %s %.2f do -> %ld pulse, %.2f rpm -> %lu pps", id,
           absolute ? "toi" : "them", angle_deg, (long)pulse, speed_rpm,
           (unsigned long)pps);

  return absolute ? ezservo_move_abs_pos(id, pulse, pps, SERVO_TIMEOUT_MS)
                  : ezservo_move_inc_pos(id, pulse, pps, SERVO_TIMEOUT_MS);
}

/* ============================================================================
 * [7] LENH CO BAN: O  R  A  S  X  Z  I
 * ============================================================================
 */

// O <id> ON|OFF - bat/tat servo (0x2A)
static esp_err_t cmd_servo(uint8_t id, int argc, char **argv) {
  if (strcasecmp(argv[0], "ON") == 0) {
    return ezservo_servo_enable(id, true, SERVO_TIMEOUT_MS);
  }

  if (strcasecmp(argv[0], "OFF") == 0) {
    return ezservo_servo_enable(id, false, SERVO_TIMEOUT_MS);
  }

  printf("Tham so phai la ON hoac OFF\n");
  return ESP_ERR_INVALID_ARG;
}

// cmd_move: ham dung chung cho R va A. Doc <goc> <rpm> roi goi servo_move().
static esp_err_t cmd_move(uint8_t id, char **argv, bool absolute) {
  float angle_deg;
  float speed_rpm;

  if (!parse_float(argv[0], &angle_deg) || !parse_float(argv[1], &speed_rpm)) {
    printf("Goc / toc do khong hop le: %s %s\n", argv[0], argv[1]);
    return ESP_ERR_INVALID_ARG;
  }

  return servo_move(id, angle_deg, speed_rpm, absolute);
}

// R <id> <goc> <rpm> - quay TUONG DOI (0x35)
static esp_err_t cmd_move_rel(uint8_t id, int argc, char **argv) {
  return cmd_move(id, argv, false);
}

// A <id> <goc> <rpm> - quay TUYET DOI so voi goc 0 (0x34)
static esp_err_t cmd_move_abs(uint8_t id, int argc, char **argv) {
  return cmd_move(id, argv, true);
}

// S <id> - dung motor CO giam toc (0x31). Dong thoi huy tim Home cua ID do.
static esp_err_t cmd_stop(uint8_t id, int argc, char **argv) {
  s_home_run[id] = false;
  traj_exec_abort(); // dung 1 truc thi huy luon quy dao PTP/SEQ dang chay
  return ezservo_move_stop(id, SERVO_TIMEOUT_MS);
}

// X <id> - dung KHAN CAP (0x32), KHONG giam toc
static esp_err_t cmd_estop(uint8_t id, int argc, char **argv) {
  s_home_run[id] = false;
  traj_exec_abort();
  return ezservo_emergency_stop(id, SERVO_TIMEOUT_MS);
}

// Z <id> - dat vi tri hien tai = 0 (0x56)
static esp_err_t cmd_zero(uint8_t id, int argc, char **argv) {
  return ezservo_clear_position(id, SERVO_TIMEOUT_MS);
}

// I <id> - doc trang thai chan input (0x22), in dang hex
static esp_err_t cmd_io_input(uint8_t id, int argc, char **argv) {
  uint32_t input;
  esp_err_t err = ezservo_get_io_input(id, &input, SERVO_TIMEOUT_MS);

  if (err == ESP_OK) {
    printf("ID %u: IO input = 0x%08lX\n", id, (unsigned long)input);
  }

  return err;
}

/* ============================================================================
 * [8] TIM HOME: N <id|ALL> +|- <rpm>
 *
 * Chay ve phia da chon:
 *   - Cham Limit  -> DAO CHIEU, chay ve phia Limit doi dien
 *   - Cham Home   -> DUNG
 * Go S <id> hoac X <id> de dung tay.
 *
 * Driver tu dung khi cham Limit (H/W Limit Stop Method). ESP32 doc IO input
 * (0x22) moi LIMIT_POLL_MS, thay Limit thi gui lenh di nguoc lai.
 * Moi ID co co chay + tham so rieng nen N ALL chay song song duoc.
 * ============================================================================
 */

typedef struct {
  uint8_t id;
  uint32_t pps;
  uint8_t dir;
} home_arg_t;

static home_arg_t s_home_arg[EZSERVO_SLAVE_ID_MAX +
                             1]; // static: task doc sau khi cmd_home ket thuc

// limit_bit: bit input cua Limit ma servo se cham khi chay theo chieu dir
static inline uint32_t limit_bit(uint8_t dir) {
  return (dir == EZSERVO_LIMIT_DIR_PLUS) ? EZSERVO_IN_LIMIT_PLUS
                                         : EZSERVO_IN_LIMIT_MINUS;
}

/*
 * home_task: moi vong lap (chu ky LIMIT_POLL_MS):
 *   1. Doc IO input. Loi -> thoat.
 *   2. Cham ORIGIN -> thoat (dung).
 *   3. Dang cho roi Limit vua dao chieu: bit Limit ve 0 thi bo co cho;
 *      qua LIMIT_LEAVE_MS van chua roi -> bao loi, thoat.
 *   4. Cham Limit cua chieu dang chay -> doi chieu, gui move_to_limit nguoc
 * lai. Thoat vong lap -> ezservo_move_stop() roi tu huy task. Debug: "khong roi
 * khoi Limit" -> kiem tra NO/NC va parameter 16.
 */
static void home_task(void *arg) {
  home_arg_t a = *(home_arg_t *)arg;
  bool leaving = false;
  uint32_t leave_bit = 0;
  int leave_ms = 0;

  printf("ID %u: tim Home, cham Limit dao chieu, cham Home dung. Go S %u de "
         "dung tay\n",
         a.id, a.id);

  esp_err_t err = ezservo_move_to_limit(a.id, a.pps, a.dir, SERVO_TIMEOUT_MS);

  if (err != ESP_OK) {
    printf(
        "ID %u: khong chay duoc (Servo OFF / dang chay / Limit ON san?): %s\n",
        a.id, esp_err_to_name(err));
    s_home_run[a.id] = false;
    vTaskDelete(NULL);
    return;
  }

  while (s_home_run[a.id]) {
    // --- 1. Doc IO input ---
    uint32_t input = 0;
    err = ezservo_get_io_input(a.id, &input, SERVO_TIMEOUT_MS);

    if (err != ESP_OK) {
      printf("ID %u: doc IO loi: %s\n", a.id, esp_err_to_name(err));
      break;
    }

    // --- 2. Cham Home -> dung ---
    if (input & EZSERVO_IN_ORIGIN) {
      printf("ID %u: cham Home -> dung\n", a.id);
      break;
    }

    if (leaving) {
      // --- 3. Cho roi khoi Limit sau khi dao chieu ---
      if ((input & leave_bit) == 0) {
        leaving = false;
        leave_ms = 0;
      } else if ((leave_ms += LIMIT_POLL_MS) >= LIMIT_LEAVE_MS) {
        printf("ID %u: khong roi khoi Limit, kiem tra NO/NC / parameter 16\n",
               a.id);
        break;
      }
    } else if (input & limit_bit(a.dir)) {
      // --- 4. Cham Limit -> dao chieu ---
      leave_bit = limit_bit(a.dir);
      a.dir = (a.dir == EZSERVO_LIMIT_DIR_PLUS) ? EZSERVO_LIMIT_DIR_MINUS
                                                : EZSERVO_LIMIT_DIR_PLUS;

      printf("ID %u: cham Limit%s -> dao sang Limit%s\n", a.id,
             (a.dir == EZSERVO_LIMIT_DIR_MINUS) ? "+" : "-",
             (a.dir == EZSERVO_LIMIT_DIR_MINUS) ? "-" : "+");

      vTaskDelay(pdMS_TO_TICKS(300));

      err = ezservo_move_to_limit(a.id, a.pps, a.dir, SERVO_TIMEOUT_MS);

      if (err != ESP_OK) {
        printf("ID %u: lenh dao chieu bi driver tu choi: %s -> dung\n", a.id,
               esp_err_to_name(err));
        break;
      }

      leaving = true;
      leave_ms = 0;
    }

    vTaskDelay(pdMS_TO_TICKS(LIMIT_POLL_MS));
  }

  (void)ezservo_move_stop(a.id, SERVO_TIMEOUT_MS);
  s_home_run[a.id] = false;
  printf("ID %u: het tim Home\n", a.id);
  vTaskDelete(NULL);
}

/*
 * cmd_home: N <id|ALL> +|- <rpm> - kiem tra tham so roi tao home_task.
 * Tu choi neu Home dang ON hoac ID do dang tim Home (go S truoc).
 */
static esp_err_t cmd_home(uint8_t id, int argc, char **argv) {
  // --- Chieu bat dau ---
  uint8_t dir;

  if (strcmp(argv[0], "+") == 0) {
    dir = EZSERVO_LIMIT_DIR_PLUS;
  } else if (strcmp(argv[0], "-") == 0) {
    dir = EZSERVO_LIMIT_DIR_MINUS;
  } else {
    printf("Chieu phai la + (chay ve Limit+) hoac - (ve Limit-)\n");
    return ESP_ERR_INVALID_ARG;
  }

  // --- Toc do rpm -> pps ---
  float speed_rpm;

  if (!parse_float(argv[1], &speed_rpm)) {
    printf("Toc do khong hop le: %s\n", argv[1]);
    return ESP_ERR_INVALID_ARG;
  }

  int32_t dummy_pulse;
  uint32_t pps;
  esp_err_t err =
      servo_convert(id, 360.0f, speed_rpm, true, &dummy_pulse, &pps);

  if (err != ESP_OK) {
    return err;
  }

  // --- Dieu kien an toan ---
  if (s_home_run[id]) {
    printf("ID %u: dang tim Home, go S %u truoc\n", id, id);
    return ESP_ERR_INVALID_STATE;
  }

  uint32_t input;
  err = ezservo_get_io_input(id, &input, SERVO_TIMEOUT_MS);

  if (err != ESP_OK) {
    return err;
  }

  if (input & EZSERVO_IN_ORIGIN) {
    printf("ID %u: Home dang ON, khong chay\n", id);
    return ESP_ERR_INVALID_STATE;
  }

  // --- Tao task ---
  s_home_arg[id] = (home_arg_t){.id = id, .pps = pps, .dir = dir};
  s_home_run[id] = true;

  if (xTaskCreate(home_task, "home", 4096, &s_home_arg[id], 5, NULL) !=
      pdPASS) {
    s_home_run[id] = false;
    return ESP_ERR_NO_MEM;
  }

  return ESP_OK;
}

/* ============================================================================
 * [9] IO OUTPUT: Y <id> <0~8> ON|OFF   va   U <id>
 * ============================================================================
 */

// Ten tin hieu ngo ra theo bit 0~31 (manual muc 2.2.3), dung de in lenh U
static const char *const s_out_bit_name[32] = {
    "CompareOut", "Inposition", "Alarm",      "Moving",      "Acc/Dec",
    "ACK",        "END",        "AlarmBlink", "OrgSearchOK", "ServoReady",
    "reserved",   "reserved",   "PT Out0",    "PT Out1",     "PT Out2",
    "UserOUT0",   "UserOUT1",   "UserOUT2",   "UserOUT3",    "UserOUT4",
    "UserOUT5",   "UserOUT6",   "UserOUT7",   "UserOUT8",    "bit24",
    "bit25",      "bit26",      "bit27",      "bit28",       "bit29",
    "bit30",      "bit31",
};

#define USER_OUT_FIRST_BIT 15 // UserOUT0 nam o bit 15
#define USER_OUT_COUNT 9      // UserOUT0 ~ UserOUT8

// Y <id> <0~8> ON|OFF - bat/tat 1 User OUT (0x20)
static esp_err_t cmd_set_output(uint8_t id, int argc, char **argv) {
  char *end;
  long n = strtol(argv[0], &end, 10);

  if (*end != '\0' || n < 0 || n >= USER_OUT_COUNT) {
    printf("So User OUT phai tu 0 ~ %d\n", USER_OUT_COUNT - 1);
    return ESP_ERR_INVALID_ARG;
  }

  uint32_t bit = 1UL << (USER_OUT_FIRST_BIT + n);

  if (strcasecmp(argv[1], "ON") == 0) {
    return ezservo_set_io_output(id, bit, 0, SERVO_TIMEOUT_MS);
  }

  if (strcasecmp(argv[1], "OFF") == 0) {
    return ezservo_set_io_output(id, 0, bit, SERVO_TIMEOUT_MS);
  }

  printf("Tham so phai la ON hoac OFF\n");
  return ESP_ERR_INVALID_ARG;
}

// U <id> - doc trang thai ngo ra (0x23), in ten cac tin hieu dang ON
static esp_err_t cmd_get_output(uint8_t id, int argc, char **argv) {
  uint32_t output;

  esp_err_t err = ezservo_get_io_output(id, &output, SERVO_TIMEOUT_MS);

  if (err != ESP_OK) {
    return err;
  }

  printf("ID %u: IO output = 0x%08lX :", id, (unsigned long)output);

  if (output == 0) {
    printf(" khong co tin hieu nao ON");
  }

  for (int bit = 0; bit < 32; bit++) {
    if (output & (1UL << bit)) {
      printf(" %s", s_out_bit_name[bit]);
    }
  }

  printf("\n");

  return ESP_OK;
}

/* ============================================================================
 * [9b] RELAY: P <1~4|ALL> ON|OFF        (GPIO cua ESP32, KHONG qua RS485)
 *
 * Relay 1~4 noi voi RELAY_1..RELAY_4 (xem muc [2]). Muc kich ON/OFF doi
 * bang RELAY_ACTIVE_LEVEL. Luc khoi dong tat ca relay o trang thai OFF.
 * Lenh khong nam trong s_commands vi "so relay" khac "ID servo".
 * ============================================================================
 */

// relay_set: dat 1 relay (idx 0~3) ON/OFF va luu trang thai
static void relay_set(int idx, bool on) {
  gpio_set_level(s_relay_pins[idx],
                 on ? RELAY_ACTIVE_LEVEL : !RELAY_ACTIVE_LEVEL);
  s_relay_on[idx] = on;
}

/*
 * relay_init: cau hinh 4 chan relay la ngo ra, dat OFF TRUOC khi bat ngo ra
 * de relay khong bi nhay luc khoi dong. Goi 1 lan trong app_main.
 */
static void relay_init(void) {
  for (int i = 0; i < RELAY_COUNT; i++) {
    gpio_set_level(s_relay_pins[i], !RELAY_ACTIVE_LEVEL);

    gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << s_relay_pins[i],
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };

    gpio_config(&cfg);
    relay_set(i, false);
  }

  ESP_LOGI(TAG, "Khoi tao %d relay thanh cong (tat ca OFF)", RELAY_COUNT);
}

// relay_print_state: in trang thai ON/OFF cua 4 relay
static void relay_print_state(void) {
  printf("Relay:");

  for (int i = 0; i < RELAY_COUNT; i++) {
    printf("  R%d(GPIO%d)=%s", i + 1, (int)s_relay_pins[i],
           s_relay_on[i] ? "ON" : "OFF");
  }

  printf("\n");
}

/*
 * cmd_relay: P <1~4|ALL> ON|OFF
 *   P            -> chi in trang thai cac relay
 *   P 2 ON       -> relay 2 dong
 *   P ALL OFF    -> tat ca relay ngat
 */
static void cmd_relay(int argc, char **argv) {
  if (argc == 0) {
    relay_print_state();
    return;
  }

  if (argc != 2) {
    printf("Sai cu phap. P <1~%d|ALL> ON|OFF   vd: P 1 ON   P ALL OFF\n",
           RELAY_COUNT);
    return;
  }

  // --- Doc ON/OFF ---
  bool on;

  if (strcasecmp(argv[1], "ON") == 0) {
    on = true;
  } else if (strcasecmp(argv[1], "OFF") == 0) {
    on = false;
  } else {
    printf("Tham so phai la ON hoac OFF\n");
    return;
  }

  // --- Doc so relay hoac ALL ---
  if (strcasecmp(argv[0], "ALL") == 0) {
    for (int i = 0; i < RELAY_COUNT; i++) {
      relay_set(i, on);
    }
  } else {
    char *end;
    long n = strtol(argv[0], &end, 10);

    if (end == argv[0] || *end != '\0' || n < 1 || n > RELAY_COUNT) {
      printf("So relay phai tu 1 ~ %d hoac ALL\n", RELAY_COUNT);
      return;
    }

    relay_set((int)(n - 1), on);
  }

  relay_print_state();
}

/* ============================================================================
 * [10] JOG: J <id|ALL> +|- <rpm>   (FAS_MoveVelocity, 0x37)
 *
 * Chay lien tuc theo CHIEU va TOC DO da nhap, theo cac dieu kien parameter
 * hien tai cua driver. Khong tu dung: go S <id> (co giam toc) hoac
 * X <id> (khan cap) de dung. Cham Limit se dung theo cai dat cua driver.
 * ============================================================================
 */

/*
 * cmd_jog: J <id|ALL> +|- <rpm>
 *   + -> +Jog (1), - -> -Jog (0).
 *   rpm doi sang pps qua servo_convert (dung chung SERVO_PULSE_PER_REV);
 *   goc 360 chi de tai su dung servo_convert, khong dung lam khoang chay.
 * Debug: driver tu choi (ESP_FAIL) khi Servo OFF, Alarm, dang chay lenh khac.
 */
static esp_err_t cmd_jog(uint8_t id, int argc, char **argv) {
  // --- Doc chieu ---
  uint8_t dir;

  if (strcmp(argv[0], "+") == 0) {
    dir = EZSERVO_JOG_DIR_PLUS;
  } else if (strcmp(argv[0], "-") == 0) {
    dir = EZSERVO_JOG_DIR_MINUS;
  } else {
    printf("Chieu phai la + (Jog duong) hoac - (Jog am)\n");
    return ESP_ERR_INVALID_ARG;
  }

  // --- Doc toc do, doi sang pps ---
  float speed_rpm;

  if (!parse_float(argv[1], &speed_rpm)) {
    printf("Toc do khong hop le: %s\n", argv[1]);
    return ESP_ERR_INVALID_ARG;
  }

  int32_t dummy_pulse;
  uint32_t pps;
  esp_err_t err =
      servo_convert(id, 360.0f, speed_rpm, true, &dummy_pulse, &pps);

  if (err != ESP_OK) {
    return err;
  }

  ESP_LOGI(TAG, "ID %u: Jog %s, %.2f rpm -> %lu pps (S/X de dung)", id,
           (dir == EZSERVO_JOG_DIR_PLUS) ? "+" : "-", speed_rpm,
           (unsigned long)pps);

  // --- Gui lenh Jog (0x37) ---
  return ezservo_move_velocity(id, pps, dir, SERVO_TIMEOUT_MS);
}

/* ============================================================================
 * [11] DONG HOC THUAN: F <id> <goc|mm> <rpm> [...]
 *
 * Nhap goc/mm O TRUC RA cua 1~4 khop, tu quy doi qua ty so truyen, chay
 * TUYET DOI, roi in vi tri diem cuoi (X, Y, Z).
 *
 *   q1 (ID1), q2 (ID2), q4 (ID4): khop quay, nhap DO o truc ra.
 *   q3 (ID3): khop tinh tien, nhap MM o truc ra (vitme), 1 vong vitme
 *             di duoc Q3_MM_PER_REV mm.
 *
 * HAI LUONG DU LIEU TACH BIET (quan trong khi debug):
 *
 *   (A) LUONG CHAY MOTOR:
 *       gia tri nhap --(ID2: cong q1)--> drive_value
 *                    --(nhan ty so truyen)--> goc truc dong co
 *                    --> servo_convert --> ezservo_move_abs_pos
 *       + Servo ID2 phu thuoc link1 nen goc gui servo 2 = q1 + q2.
 *       + Dang cham Limit+/- thi tu choi chay khop do.
 *
 *   (B) LUONG TINH VI TRI (FK):
 *       gia tri nhap THO (khong nhan ty so truyen, khong cong q1)
 *                    --> s_joint --(dao dau q1,q2 theo FK_SIGN_*)-->
 *                    robot_fk_calculate --> X, Y, Z
 *
 * Goc truc dong co = gia tri o truc ra * ty so truyen.
 * ============================================================================
 */

/* --------------------------------------------------------------------------
 * 11.1 Ham phu tro
 * -------------------------------------------------------------------------- */

/*
 * joint_index_from_id: ID that cua driver (1~4) -> chi so mang khop (0~3)
 * dung cho s_gear_ratio[] / s_joint.
 * ID1=q1(idx0), ID2=q2(idx1), ID3=q3(idx2), ID4=q4(idx3).
 */
static inline uint8_t joint_index_from_id(uint8_t id) {
  return (uint8_t)(id - 1);
}

/*
 * joint_value_to_motor_deg: doi gia tri o truc ra sang goc TRUC DONG CO (do).
 *   Khop quay: motor_deg = value * ty so truyen
 *   Khop q3  : mm -> vong vitme (value / Q3_MM_PER_REV)
 *              -> vong dong co (* ty so truyen) -> do (* 360)
 * Ket qua dua vao servo_convert() / ezservo_move_abs_pos().
 * Debug: neu servo quay sai goc, in gia tri tra ve cua ham nay.
 */
static double joint_value_to_motor_deg(uint8_t id, double value) {
  uint8_t idx = joint_index_from_id(id);

  if (idx == 2) {
    double output_rev = value / Q3_MM_PER_REV; // so vong truc vitme (truc ra)
    double motor_rev = output_rev * s_gear_ratio[idx]; // so vong truc dong co
    return motor_rev * 360.0;
  }

  return value * s_gear_ratio[idx];
}

/*
 * joint_is_at_limit: doc IO input (0x22), true neu Limit+ hoac Limit- dang ON.
 * Neu doc IO loi tam thoi thi tra false (khong chan nham); Limit phan cung
 * cua driver van bao ve.
 */
static bool joint_is_at_limit(uint8_t id) {
  uint32_t input = 0;

  if (ezservo_get_io_input(id, &input, SERVO_TIMEOUT_MS) != ESP_OK) {
    // Doc IO loi tam thoi: khong chan nham, de servo_convert/driver
    // tu kiem tra further; Limit phan cung cua driver van bao ve.
    return false;
  }

  return (input & (EZSERVO_IN_LIMIT_PLUS | EZSERVO_IN_LIMIT_MINUS)) != 0;
}

/*
 * joint_state_store: luu gia tri khop THO (chua nhan ty so truyen) vao
 * s_joint. Chi goi sau khi servo da nhan lenh chay thanh cong.
 */
static void joint_state_store(uint8_t id, double value) {
  switch (joint_index_from_id(id)) {
  case 0:
    s_joint.q1 = value;
    break;
  case 1:
    s_joint.q2 = value;
    break;
  case 2:
    s_joint.q3 = value;
    break;
  case 3:
    s_joint.q4 = value;
    break;
  default:
    break;
  }
}

/* --------------------------------------------------------------------------
 * 11.2 Luong (B): tinh va in vi tri diem cuoi
 * -------------------------------------------------------------------------- */

/*
 * print_fk: tinh dong hoc thuan tu s_joint va in ra q1..q4 + X Y Z.
 * Tao ban sao fk_joint de dao dau q1, q2 (FK_SIGN_*), s_joint van giu
 * nguyen so nguoi dung nhap. Khong lien quan gi den viec chay motor.
 */
static void print_fk(void) {
  robot_fk_result_t result;

  // Ban sao dung rieng cho tinh vi tri: dao dau q1, q2 theo quy uoc tinh tay
  robot_joint_state_t fk_joint = {
      .q1 = -1 * s_joint.q1,
      .q2 = -1 * s_joint.q2,
      .q3 = s_joint.q3,
      .q4 = s_joint.q4,
  };

  esp_err_t err = robot_fk_calculate(&s_robot_fk_config, &fk_joint, &result);

  if (err != ESP_OK) {
    printf("Tinh dong hoc thuan that bai: %s\n", esp_err_to_name(err));
    return;
  }

  // In goc theo quy uoc NGUOI NHAP (= fk_joint), khong in goc quy uoc servo
  // (s_joint da nhan dau q1, q2) nen nhap F 1 60 thi in q1=60.
  printf("FK  q1=%.2f do  q2=%.2f do  q3=%.2f mm  q4=%.2f do\n", fk_joint.q1,
         fk_joint.q2, fk_joint.q3, fk_joint.q4);
  printf("    Vi tri diem cuoi: X=%.3f mm  Y=%.3f mm  Z=%.3f mm\n",
         result.position.x, result.position.y, result.position.z);
}
/* --------------------------------------------------------------------------
 * 11.2b BAO VE LIMIT KHI DANG CHAY (lenh F, K, GH)
 *
 * Sau khi gui xong lenh chay cho cac khop, 1 task ngan doc co trang thai
 * (0x40) cua cac khop do moi GUARD_POLL_MS:
 *   - Co Limit+/Limit- bat len          -> DUNG CA 4 servo.
 *   - Co ALARM, hoac doc loi lien tiep  -> DUNG CA 4 servo.
 *   - Cac khop da het chay              -> task tu ket thuc (khong quet mai).
 * Khong chay khi dang tim Home (lenh N) de khong pha co che dao chieu.
 * Truoc khi chay, fk_move_joint() da tu choi khop nao dang cham Limit, nen
 * "co Limit bat" trong luc chay chinh la vua cham. Driver van tu dung truc
 * cham Limit bang phan cung; task nay dung cac truc con lai va cap nhat lai
 * s_joint theo encoder.
 * -------------------------------------------------------------------------- */

#define GUARD_POLL_MS 30 // Chu ky doc co trang thai
#define GUARD_FAIL_MAX 3 // Doc loi lien tiep bay nhieu lan thi dung het
#define GUARD_GRACE_MS                                                         \
  500 // Cho khop kip bat dau chay, qua ma chua chay = da dung
#define GUARD_MAX_MS 180000 // Chong treo: theo doi toi da 3 phut
#define GUARD_USE_ESTOP                                                        \
  0 // 0 = dung co giam toc (0x31), 1 = dung khan cap (0x32)
#define GUARD_LIMIT_FLAGS                                                      \
  (EZSERVO_FLAG_HW_POS_LIMIT | EZSERVO_FLAG_HW_NEG_LIMIT)

static volatile uint8_t s_guard_pending =
    0;                                    // bit i: khop idx i vua duoc gui lenh
static volatile uint8_t s_guard_mask = 0; // cac khop task dang theo doi
static volatile bool s_guard_run = false;
static volatile TickType_t s_guard_t0[SERVO_COUNT];
static volatile bool s_guard_seen[SERVO_COUNT];

static bool guard_home_running(void) {
  for (int i = 0; i < SERVO_COUNT; i++) {
    if (s_home_run[s_servo_ids[i]]) {
      return true;
    }
  }

  return false;
}

static void guard_stop_all(void) {
  for (int i = 0; i < SERVO_COUNT; i++) {
#if GUARD_USE_ESTOP
    (void)ezservo_emergency_stop(s_servo_ids[i], SERVO_TIMEOUT_MS);
#else
    (void)ezservo_move_stop(s_servo_ids[i], SERVO_TIMEOUT_MS);
#endif
  }
}

// Doc vi tri that (0x53) cua 4 servo -> cap nhat s_joint (quy uoc servo)
static void guard_sync_joint(void) {
  double drive[SERVO_COUNT];

  for (int i = 0; i < SERVO_COUNT; i++) {
    int32_t pos = 0;

    if (ezservo_get_actual_pos(s_servo_ids[i], &pos, SERVO_TIMEOUT_MS) !=
        ESP_OK) {
      printf("Khong doc duoc vi tri ID %u -> s_joint co the khong con dung\n",
             s_servo_ids[i]);
      return;
    }

    double motor_deg = (double)pos * 360.0 / SERVO_PULSE_PER_REV;

    drive[i] = (i == 2) ? motor_deg / 360.0 / s_gear_ratio[i] * Q3_MM_PER_REV
                        : motor_deg / s_gear_ratio[i];
  }

  s_joint.q1 = drive[0];
  s_joint.q2 = drive[1] - drive[0]; // servo2 = q1 + q2
  s_joint.q3 = drive[2];
  s_joint.q4 = drive[3];
}

static void limit_guard_task(void *arg) {
  (void)arg;

  int fail[SERVO_COUNT] = {0};
  bool tripped = false;

  while (!tripped) {
    if (guard_home_running()) {
      break; // dang tim Home: de code tim Home tu xu ly Limit
    }

    uint8_t mask = s_guard_mask;
    bool busy = false;
    TickType_t now = xTaskGetTickCount();

    for (int i = 0; i < SERVO_COUNT && !tripped; i++) {
      if (!(mask & (1u << i))) {
        continue;
      }

      uint32_t elapsed_ms =
          (uint32_t)(now - s_guard_t0[i]) * portTICK_PERIOD_MS;
      uint32_t st = 0;
      esp_err_t err =
          ezservo_get_axis_status(s_servo_ids[i], &st, SERVO_TIMEOUT_MS);

      if (err != ESP_OK) {
        if (++fail[i] >= GUARD_FAIL_MAX) {
          printf("!!! ID %u mat giao tiep khi dang chay -> DUNG CA %d SERVO\n",
                 s_servo_ids[i], SERVO_COUNT);
          tripped = true;
        }

        busy = true;
        continue;
      }

      fail[i] = 0;

      if (st & GUARD_LIMIT_FLAGS) {
        printf("!!! ID %u cham Limit%s%s khi dang chay -> DUNG CA %d SERVO\n",
               s_servo_ids[i], (st & EZSERVO_FLAG_HW_POS_LIMIT) ? "+" : "",
               (st & EZSERVO_FLAG_HW_NEG_LIMIT) ? "-" : "", SERVO_COUNT);
        tripped = true;
      } else if (st & EZSERVO_FLAG_ERROR_ALL) {
        printf("!!! ID %u bao ALARM khi dang chay -> DUNG CA %d SERVO\n",
               s_servo_ids[i], SERVO_COUNT);
        tripped = true;
      } else if (st & EZSERVO_FLAG_MOTIONING) {
        s_guard_seen[i] = true;
        busy = (elapsed_ms < GUARD_MAX_MS) || busy;
      } else if (!s_guard_seen[i] && elapsed_ms < GUARD_GRACE_MS) {
        busy = true; // lenh vua gui, chua kip bat dau chay
      }
    }

    if (tripped || !busy) {
      break;
    }

    vTaskDelay(pdMS_TO_TICKS(GUARD_POLL_MS));
  }

  if (tripped) {
    guard_stop_all();

    // Doi cac khop dung han (toi da ~2 s) roi moi doc vi tri
    for (int w = 0; w < 20; w++) {
      vTaskDelay(pdMS_TO_TICKS(100));
      bool moving = false;

      for (int i = 0; i < SERVO_COUNT; i++) {
        uint32_t st = 0;

        if (ezservo_get_axis_status(s_servo_ids[i], &st, SERVO_TIMEOUT_MS) !=
                ESP_OK ||
            (st & EZSERVO_FLAG_MOTIONING)) {
          moving = true;
        }
      }

      if (!moving) {
        break;
      }
    }

    guard_sync_joint();
    printf("Da dung. Vi tri cap nhat theo encoder. Dua khop ra khoi Limit "
           "truoc khi chay tiep.\n");
    print_fk();
  }

  s_guard_mask = 0;
  s_guard_run = false;
  vTaskDelete(NULL);
}

/*
 * limit_guard_go: goi SAU KHI da gui lenh chay cho tat ca khop (de task khong
 * tranh bus voi luc dang gui). Neu task dang chay thi chi them khop vao.
 */
static void limit_guard_go(void) {
  uint8_t pend = s_guard_pending;

  s_guard_pending = 0;

  if (pend == 0) {
    return;
  }

  TickType_t now = xTaskGetTickCount();

  for (int i = 0; i < SERVO_COUNT; i++) {
    if (pend & (1u << i)) {
      s_guard_t0[i] = now;
      s_guard_seen[i] = false;
    }
  }

  s_guard_mask |= pend;

  if (s_guard_run) {
    return;
  }

  s_guard_run = true;

  if (xTaskCreate(limit_guard_task, "limit_guard", 4096, NULL, 5, NULL) !=
      pdPASS) {
    s_guard_run = false;
    s_guard_mask = 0;
    printf("Khong tao duoc task bao ve Limit -> chay KHONG co bao ve\n");
  }
}
/* --------------------------------------------------------------------------
 * 11.2c Lenh POS: DOC GOC THAT (encoder) -> DONG HOC THUAN -> in X Y Z
 *
 * Doc vi tri thuc (0x53) cua 4 servo, doi ra goc/mm cua tung khop (chia ty so
 * truyen, servo2 = q1 + q2 nen q2 = drive2 - drive1), cap nhat s_joint, roi
 * goi print_fk() de in q1..q4 va X Y Z.
 *
 * Vi tri doc ra la so voi goc 0 do lenh Z / tim Home dat. Muon X Y Z dung thi
 * luc dat goc 0 (Z) robot phai o dung tu the home (q = 0).
 * Chi doc, khong dieu khien motor nen dung duoc ca khi servo dang OFF.
 * -------------------------------------------------------------------------- */
static esp_err_t cmd_read_pos(void) {
  double drive[SERVO_COUNT];
  int32_t pulse[SERVO_COUNT];

  for (int i = 0; i < SERVO_COUNT; i++) {
    esp_err_t err =
        ezservo_get_actual_pos(s_servo_ids[i], &pulse[i], SERVO_TIMEOUT_MS);

    if (err != ESP_OK) {
      printf("POS: khong doc duoc vi tri ID %u (%s) -> huy, khong cap nhat\n",
             s_servo_ids[i], esp_err_to_name(err));
      return err;
    }

    double motor_deg = (double)pulse[i] * 360.0 / SERVO_PULSE_PER_REV;

    // Khop tinh tien (idx 2): truc motor -> vong vitme -> mm
    drive[i] = (i == 2) ? motor_deg / 360.0 / s_gear_ratio[i] * Q3_MM_PER_REV
                        : motor_deg / s_gear_ratio[i];

    printf("ID %u: %ld pulse -> truc motor %.2f do -> khop %.3f %s\n",
           s_servo_ids[i], (long)pulse[i], motor_deg, drive[i],
           (i == 2) ? "mm" : "do");
  }

  // Luu theo quy uoc SERVO (giong fk_move_joint): servo2 = q1 + q2
  s_joint.q1 = drive[0];
  s_joint.q2 = drive[1] - drive[0];
  s_joint.q3 = drive[2];
  s_joint.q4 = drive[3];

  printf("Goc servo: q1=%.2f q2=%.2f q3=%.2f q4=%.2f (ID2 truyen %.2f)\n",
         s_joint.q1, s_joint.q2, s_joint.q3, s_joint.q4, drive[1]);

  print_fk();
  return ESP_OK;
}
/* --------------------------------------------------------------------------
 * 11.3 Luong (A): chay 1 khop
 * -------------------------------------------------------------------------- */

/*
 * fk_move_joint: chay TUYET DOI 1 khop, co kiem tra Limit.
 *   value       : gia tri khop that (q) dung cho dong hoc thuan (do hoac mm)
 *   drive_value : gia tri O TRUC RA thuc su gui cho servo. Thuong = value,
 *                 rieng servo ID2 (do phu thuoc link1) = q1 + q2.
 * FK luu/tinh theo value, con ty so truyen + lenh chay dung drive_value.
 *
 * Cac buoc: kiem tra Limit -> doi sang goc motor -> servo_convert
 *           -> ezservo_move_abs_pos -> luu s_joint (chi khi chay thanh cong).
 * Debug: log "ty so truyen ... -> truc dong co ... -> pulse ... -> pps"
 *        cho thay tung buoc quy doi.
 */
static esp_err_t fk_move_joint(uint8_t id, double value, double drive_value,
                               double rpm) {
  // --- Buoc 1: dang cham Limit thi khong chay ---
  if (joint_is_at_limit(id)) {
    printf(
        "ID %u: dang cham Limit+/- -> khong chay, kiem tra cam bien / vi tri\n",
        id);
    return ESP_ERR_INVALID_STATE;
  }

  // --- Buoc 2: quy doi ty so truyen, goc motor -> pulse / pps ---
  double motor_deg = joint_value_to_motor_deg(id, drive_value);
  int32_t pulse;
  uint32_t pps;
  uint8_t idx = joint_index_from_id(id);

  esp_err_t err =
      servo_convert(id, (float)motor_deg, (float)rpm, true, &pulse, &pps);

  if (err != ESP_OK) {
    return err;
  }

  ESP_LOGI(TAG,
           "ID %u: F %s=%.3f%s (gui servo %.3f%s), ty so truyen %.3f -> truc "
           "dong co %.2f do "
           "-> %ld pulse, %.2f rpm -> %lu pps",
           id, (idx == 2) ? "q3" : "goc", value, (idx == 2) ? "mm" : " do",
           drive_value, (idx == 2) ? "mm" : " do", s_gear_ratio[idx], motor_deg,
           (long)pulse, rpm, (unsigned long)pps);

  // --- Buoc 3: gui lenh chay tuyet doi ---
  err = ezservo_move_abs_pos(id, pulse, pps, SERVO_TIMEOUT_MS);

  if (err != ESP_OK) {
    return err;
  }

  // --- Buoc 4: luu gia tri tho de tinh FK ---
  joint_state_store(id, value);
  s_guard_pending |= (uint8_t)(1u << idx); // cho task bao ve Limit theo doi
  return ESP_OK;
}

/* --------------------------------------------------------------------------
 * 11.4 Lenh F
 * -------------------------------------------------------------------------- */

/*
 * cmd_fk_move: F <id> <goc|mm> <rpm> [<id> <goc|mm> <rpm> ...]
 * Nhap toi da 4 khop tren 1 dong.
 *
 * Cac buoc:
 *   1. Kiem tra cu phap, ID trong 1~4, khong trung ID. Sai thi khong chay khop
 * nao.
 *   2. Xac dinh q1_ref (de tinh servo ID2 = q1 + q2): lay q1 trong CUNG
 *      dong lenh neu co ID1, neu khong thi lay q1 da luu trong s_joint.
 *   3. Chay lan luot tung khop (fk_move_joint).
 *   4. In vi tri diem cuoi (print_fk).
 */
static esp_err_t cmd_fk_move(int argc, char **argv) {
  typedef struct {
    uint8_t id;
    double value;
    double rpm;
  } fk_move_t;

  int count = argc / 3;

  // --- Buoc 1: kiem tra tham so ---
  if (argc < 3 || argc % 3 != 0 || count > SERVO_COUNT) {
    printf("Sai cu phap. vd: F 1 90 60 2 45 60 3 50 60 4 90 60\n");
    return ESP_ERR_INVALID_ARG;
  }

  fk_move_t moves[SERVO_COUNT];

  for (int i = 0; i < count; i++) {
    bool all;
    float value_f;
    float rpm_f;

    if (!parse_target(argv[i * 3], &moves[i].id, &all) || all ||
        !parse_float(argv[i * 3 + 1], &value_f) ||
        !parse_float(argv[i * 3 + 2], &rpm_f)) {
      printf("Tham so sai o nhom %d: %s %s %s\n", i + 1, argv[i * 3],
             argv[i * 3 + 1], argv[i * 3 + 2]);
      return ESP_ERR_INVALID_ARG;
    }

    if (moves[i].id < 1 || moves[i].id > SERVO_COUNT) {
      printf("ID %u ngoai pham vi 1~%d (F chi dung cho 4 khop tay may)\n",
             moves[i].id, SERVO_COUNT);
      return ESP_ERR_INVALID_ARG;
    }

    for (int k = 0; k < i; k++) {
      if (moves[k].id == moves[i].id) {
        printf("ID %u bi lap lai\n", moves[i].id);
        return ESP_ERR_INVALID_ARG;
      }
    }

    moves[i].value = value_f * s_servo_sign[joint_index_from_id(moves[i].id)];
    moves[i].rpm = rpm_f;
  }

  // --- Buoc 2: tim q1_ref cho servo ID2 ---
  /* Servo ID2 phu thuoc link1 nen goc gui servo = q1 + q2.
   * q1 lay theo gia tri nhap trong CUNG dong lenh (neu co ID1),
   * neu khong co thi lay q1 hien tai da luu. Tinh truoc khi chay de
   * khong phu thuoc thu tu nhap tren dong lenh. */
  double q1_ref = s_joint.q1;
  bool q1_in_cmd = false;
  bool q2_in_cmd = false;

  for (int i = 0; i < count; i++) {
    if (moves[i].id == 1) {
      q1_ref = moves[i].value;
      q1_in_cmd = true;
    }
    if (moves[i].id == 2) {
      q2_in_cmd = true;
    }
  }

  if (q1_in_cmd && !q2_in_cmd) {
    printf("Luu y: doi q1 ma khong nhap ID2 -> servo ID2 khong chay, "
           "q2 that se lech theo q1. Nen nhap kem ID2.\n");
  }

  // --- Buoc 3: chay lan luot tung khop ---
  esp_err_t first_err = ESP_OK; // loi dau tien neu co khop chay that bai

  for (int i = 0; i < count; i++) {
    double drive_value = moves[i].value;

    if (moves[i].id == 2) {
      drive_value = q1_ref + moves[i].value; // servo2 = q1 + q2
    }

    esp_err_t err =
        fk_move_joint(moves[i].id, moves[i].value, drive_value, moves[i].rpm);
    log_result("Dong hoc thuan", moves[i].id, err);

    if (err != ESP_OK && first_err == ESP_OK) {
      first_err = err;
    }
  }
  limit_guard_go(); // bat bao ve Limit sau khi da gui xong cac khop
  // --- Buoc 4: in vi tri diem cuoi ---
  print_fk();

  return first_err;
}

/* ============================================================================
 * [11b] DONG HOC NGHICH: K <x> <y> <z> <phi> <rpm1> <rpm2> <rpm3> <rpm4>
 *
 * Nhap vi tri diem cuoi (x, y, z [mm]), goc xoay tool phi [do] va toc do
 * [rpm, tren TRUC DONG CO, giong lenh F] cua tung khop q1..q4 (= ID1..ID4).
 *
 * Quy trinh:
 *   1. robot_ik_calculate() -> toi da 2 cap nghiem (quy uoc TINH TAY).
 *   2. Doi sang quy uoc SERVO: q1, q2 nhan dau tru (FK_SIGN_*), q3, q4 giu
 * nguyen.
 *   3. Chon cap nghiem GAN goc hien tai nhat (s_joint, cung quy uoc servo).
 *   4. Kiem tra truoc tat ca khop (goc/toc do hop le), roi chay bang
 *      fk_move_joint() - giong het lenh F (ty so truyen, servo2 = q1 + q2,
 *      chan khi cham Limit, cap nhat s_joint).
 *   5. In lai vi tri diem cuoi bang FK de doi chieu voi muc tieu.
 * ============================================================================
 */

/*
 * ik_to_servo_convention: doi nghiem IK (quy uoc tinh tay) sang quy uoc servo.
 * Ngich dao voi print_fk(): FK dung (FK_SIGN * goc servo) de tinh vi tri,
 * nen goc servo = FK_SIGN * goc tinh (vi FK_SIGN la +1 / -1).
 */
static robot_joint_state_t
ik_to_servo_convention(const robot_joint_state_t *calc) {
  robot_joint_state_t servo;

  servo.q1 = FK_SIGN_Q1 * calc->q1;
  servo.q2 = FK_SIGN_Q2 * calc->q2;
  servo.q3 = FK_SIGN_Q3 * calc->q3;
  servo.q4 = FK_SIGN_Q4 * calc->q4;

  return servo;
}

// ik_joint_distance: tong |chenh lech| cac khop giua 2 cap goc (do chon nghiem
// gan nhat)
static double ik_joint_distance(const robot_joint_state_t *a,
                                const robot_joint_state_t *b) {
  return fabs(a->q1 - b->q1) + fabs(a->q2 - b->q2) + fabs(a->q3 - b->q3) +
         fabs(a->q4 - b->q4);
}

/*
 * cmd_ik_move: K <x> <y> <z> <phi> <rpm1> <rpm2> <rpm3> <rpm4>
 * Debug: in ra tung nghiem (quy uoc servo) kem khoang cach toi goc hien tai
 * va nghiem duoc chon.
 */
static esp_err_t cmd_ik_move(int argc, char **argv) {
  if (argc != 8) {
    printf("Sai cu phap. K <x> <y> <z> <phi> <rpm1> <rpm2> <rpm3> <rpm4>\n"
           "  vd: K 300 100 150 0 60 60 60 60\n");
    return ESP_ERR_INVALID_ARG;
  }

  // --- Buoc 1: doc 4 gia tri muc tieu + 4 toc do ---
  float v[8];

  for (int i = 0; i < 8; i++) {
    if (!parse_float(argv[i], &v[i])) {
      printf("Tham so thu %d khong hop le: %s\n", i + 1, argv[i]);
      return ESP_ERR_INVALID_ARG;
    }
  }

  robot_ik_target_t target = {
      .x = v[0],
      .y = v[1],
      .z = v[2],
      .phi = v[3],
  };
  double rpm[SERVO_COUNT] = {v[4], v[5], v[6], v[7]};

  // --- Buoc 2: giai dong hoc nghich (quy uoc tinh tay) ---
  robot_ik_result_t ik;
  esp_err_t err = robot_ik_calculate(&s_robot_ik_config, &target, &ik);

  if (err == ESP_ERR_NOT_FOUND) {
    printf(
        "Khong co nghiem: diem (%.1f, %.1f, %.1f) phi=%.1f nam ngoai tam voi "
        "hoac vuot gioi han khop\n",
        target.x, target.y, target.z, target.phi);
    return ESP_ERR_NOT_FOUND;
  }

  if (err != ESP_OK) {
    printf("Tinh dong hoc nghich that bai: %s\n", esp_err_to_name(err));
    return err;
  }

  // --- Buoc 3: doi sang quy uoc servo, chon nghiem gan goc hien tai ---
  robot_joint_state_t sol[ROBOT_IK_MAX_SOLUTIONS];
  int best = 0;
  double best_dist = 0.0;

  printf("Goc hien tai (servo): q1=%.2f q2=%.2f q3=%.2f q4=%.2f\n", s_joint.q1,
         s_joint.q2, s_joint.q3, s_joint.q4);

  for (int i = 0; i < ik.solution_count; i++) {
    sol[i] = ik_to_servo_convention(&ik.solution[i]);

    double dist = ik_joint_distance(&sol[i], &s_joint);

    printf("  Nghiem %d (servo): q1=%.2f q2=%.2f q3=%.2f q4=%.2f  | cach hien "
           "tai %.2f\n",
           i + 1, sol[i].q1, sol[i].q2, sol[i].q3, sol[i].q4, dist);

    if (i == 0 || dist < best_dist) {
      best = i;
      best_dist = dist;
    }
  }

  printf("  -> Chon nghiem %d (gan goc hien tai nhat)\n", best + 1);

  // --- Buoc 4a: kiem tra truoc tat ca khop, tranh chay do dang ---
  double value[SERVO_COUNT] = {sol[best].q1, sol[best].q2, sol[best].q3,
                               sol[best].q4};
  double drive[SERVO_COUNT] = {sol[best].q1,
                               sol[best].q1 + sol[best].q2, // servo2 = q1 + q2
                               sol[best].q3, sol[best].q4};

  for (int i = 0; i < SERVO_COUNT; i++) {
    int32_t pulse;
    uint32_t pps;
    double motor_deg = joint_value_to_motor_deg(s_servo_ids[i], drive[i]);

    if (servo_convert(s_servo_ids[i], (float)motor_deg, (float)rpm[i], true,
                      &pulse, &pps) != ESP_OK) {
      printf("Khop ID %u khong chay duoc (goc/toc do ngoai pham vi) -> huy, "
             "khong khop nao chay\n",
             s_servo_ids[i]);
      return ESP_ERR_INVALID_ARG;
    }
  }

  // --- Buoc 4b: chay lan luot 4 khop ---
  esp_err_t first_err = ESP_OK; // loi dau tien neu co khop chay that bai

  for (int i = 0; i < SERVO_COUNT; i++) {
    esp_err_t rerr = fk_move_joint(s_servo_ids[i], value[i], drive[i], rpm[i]);
    log_result("Dong hoc nghich", s_servo_ids[i], rerr);

    if (rerr != ESP_OK && first_err == ESP_OK) {
      first_err = rerr;
    }
  }
  limit_guard_go(); // bat bao ve Limit sau khi da gui xong 4 khop
  // --- Buoc 5: in vi tri diem cuoi de doi chieu voi muc tieu ---
  printf("Muc tieu: X=%.3f Y=%.3f Z=%.3f phi=%.2f\n", target.x, target.y,
         target.z, target.phi);
  print_fk();

  return first_err;
}

/* ============================================================================
 * [12] ALARM: E <id|ALL>
 * ============================================================================
 */

// alarm_type_name: doi ma Alarm doc tu 0x2E GetAlarmType sang ten (manual tr.
// 18)
static const char *alarm_type_name(uint8_t t) {
  switch (t) {
  case EZSERVO_ALARM_NONE:
    return "Khong co Alarm";
  case EZSERVO_ALARM_OVER_CURRENT:
    return "OverCurrent";
  case EZSERVO_ALARM_OVER_SPEED:
    return "OverSpeed";
  case EZSERVO_ALARM_STEP_OUT:
    return "StepOut";
  case EZSERVO_ALARM_OVER_LOAD:
    return "OverLoad";
  case EZSERVO_ALARM_OVER_TEMP:
    return "OverTemperature";
  case EZSERVO_ALARM_BACK_EMF:
    return "BackEMF";
  case EZSERVO_ALARM_MOTOR_CONNECT:
    return "MotorConnect";
  case EZSERVO_ALARM_ENCODER_CONNECT:
    return "EncoderConnect";
  case EZSERVO_ALARM_MOTOR_POWER:
    return "MotorPower";
  case EZSERVO_ALARM_INPOSITION:
    return "Inposition";
  case EZSERVO_ALARM_SYSTEM_HALT:
    return "SystemHalt";
  case EZSERVO_ALARM_ROM_DEVICE:
    return "ROMdevice";
  case EZSERVO_ALARM_POSITION_OVERFLOW:
    return "PositionOverflow";
  default:
    return "Khong xac dinh";
  }
}

/*
 * cmd_alarm_reset: E <id|ALL> - doc loai Alarm (0x2E) roi Reset Alarm (0x2B).
 * Theo manual, Reset Alarm chi chay khi Servo dang OFF.
 */
static esp_err_t cmd_alarm_reset(uint8_t id, int argc, char **argv) {
  uint8_t alarm_type = 0;

  if (ezservo_get_alarm_type(id, &alarm_type, SERVO_TIMEOUT_MS) == ESP_OK) {
    printf("ID %u: Alarm hien tai = %u (%s)\n", id, alarm_type,
           alarm_type_name(alarm_type));
  }

  esp_err_t err = ezservo_alarm_reset(id, SERVO_TIMEOUT_MS);

  if (err == ESP_OK) {
    printf("ID %u: da gui lenh Reset Alarm (neu nguyen nhan con thi se bao "
           "Alarm lai ngay)\n",
           id);
  } else {
    printf("ID %u: Reset Alarm that bai. Theo manual, lenh nay chi chay duoc\n"
           "       khi Servo dang OFF -> thu O %u OFF roi E %u lai\n",
           id, id, id);
  }

  return err;
}

/* ============================================================================
 * [13] LENH THO: T <id> <frame type> [data ...]  (tat ca la so hex)
 * ============================================================================
 */

/*
 * cmd_raw: gui 1 frame bat ky xuong driver, in phan hoi dang hex.
 * Dung de doc/ghi parameter (0x13/0x12), luu ROM (0x10)... khi chua co
 * ham rieng. Vd: T 1 2A 01 (bat servo ID1).
 */
static esp_err_t cmd_raw(uint8_t id, int argc, char **argv) {
  uint8_t frame_type;
  uint8_t tx[CMD_MAX_TOKENS];
  size_t tx_len = 0;

  if (!parse_hex_byte(argv[0], &frame_type)) {
    printf("Frame type khong hop le: %s\n", argv[0]);
    return ESP_ERR_INVALID_ARG;
  }

  for (int i = 1; i < argc; i++) {
    if (!parse_hex_byte(argv[i], &tx[tx_len++])) {
      printf("Data khong hop le: %s\n", argv[i]);
      return ESP_ERR_INVALID_ARG;
    }
  }

  uint8_t rx[EZSERVO_FRAME_MAX_DATA_LEN];
  size_t rx_len = 0;

  esp_err_t err = ezservo_send(id, frame_type, tx, tx_len, rx, sizeof(rx),
                               &rx_len, SERVO_TIMEOUT_MS);

  if (err == ESP_OK) {
    printf("ID %u: frame 0x%02X phan hoi %u byte:", id, frame_type,
           (unsigned)rx_len);

    for (size_t i = 0; i < rx_len; i++) {
      printf(" %02X", rx[i]);
    }

    printf("\n");
  }

  return err;
}

/* ============================================================================
 * [14] BANG LENH
 *
 * Cac lenh theo dang <LENH> <ID|ALL> <tham so...>. handle_command() tra bang
 * nay de tim handler. H, X (khong ID), G, F, K, P duoc xu ly rieng trong
 * handle_command() vi khong theo dang tren.
 * Them lenh moi: viet handler o tren + them 1 dong duoi day.
 * ============================================================================
 */

static const cmd_entry_t s_commands[] = {
    {"O", 1, 1, cmd_servo, "Servo ON/OFF",
     "O <id|ALL> ON|OFF        Bat / tat servo (0x2A)"},
    {"R", 2, 2, cmd_move_rel, "Quay tuong doi",
     "R <id|ALL> <goc> <rpm>   Quay them 1 goc (0x35)"},
    {"A", 2, 2, cmd_move_abs, "Quay tuyet doi",
     "A <id|ALL> <goc> <rpm>   Quay toi goc so voi goc 0 (0x34)"},
    {"S", 0, 0, cmd_stop, "Dung motor",
     "S <id|ALL>               Dung co giam toc (0x31)"},
    {"X", 0, 0, cmd_estop, "EMERGENCY STOP",
     "X <id|ALL>               Dung khan cap, KHONG giam toc (0x32)"},
    {"Z", 0, 0, cmd_zero, "Dat goc 0",
     "Z <id|ALL>               Vi tri hien tai = 0 (0x56)"},
    {"T", 1, CMD_MAX_TOKENS - 3, cmd_raw, "Lenh tho",
     "T <id> <type> [data..]   Gui lenh bat ky, so hex. vd: T 0 2A 01"},
    {"I", 0, 0, cmd_io_input, "Doc trang thai chân input",
     "I <id|ALL>               Doc trang thai chân input (0x22)"},
    {"Y", 2, 2, cmd_set_output, "Dat ngo ra",
     "Y <id|ALL> <0~8> ON|OFF  Bat/tat User OUT 0~8 (0x20)"},
    {"U", 0, 0, cmd_get_output, "Doc ngo ra",
     "U <id|ALL>               Doc trang thai ngo ra (0x23)"},
    {"N", 2, 2, cmd_home, "Tim Home",
     "N <id|ALL> +|- <rpm>     Chay ve phia da chon, cham Limit dao chieu, "
     "cham Home dung"},
    {"J", 2, 2, cmd_jog, "Jog",
     "J <id|ALL> +|- <rpm>     Chay Jog lien tuc theo chieu + toc do, S/X de "
     "dung (0x37)"},
    {"E", 0, 0, cmd_alarm_reset, "Reset Alarm",
     "E <id|ALL>               Doc + Reset Alarm, chi chay khi Servo OFF "
     "(0x2E+0x2B)"},
};

#define CMD_COUNT (sizeof(s_commands) / sizeof(s_commands[0]))

/* ============================================================================
 * [15] MENU
 * ============================================================================
 */

// print_menu: in danh sach lenh (lenh H, va tu dong in luc khoi dong)
static void print_menu(void) {
  printf("\n");
  printf("====================================================================="
         "=\n");
  printf("   Ezi-SERVO Plus-R TEST - %d servo (ID: 0 ~ 15, ALL = tat ca)\n",
         SERVO_COUNT);
  printf("====================================================================="
         "=\n");

  // Cac lenh trong bang s_commands
  for (size_t i = 0; i < CMD_COUNT; i++) {
    printf("  %s\n", s_commands[i].usage);
  }

  // Cac lenh xu ly rieng: G, F, X (khong ID), H
  printf("  G <id> <goc> <rpm> ...   Nhieu servo cung luc, moi servo 1 goc "
         "(chay tuong doi)\n");
  printf(
      "                           vd: G 1 90 60 2 -45 30 3 180 90 4 360 60\n");
  printf("  GH [rpm]                 Go Home: chay TUYET DOI ca 4 khop ve goc 0"
         "(sau khi dat Home/Z)\n");
  printf("  F <id> <goc|mm> <rpm> [<id> <goc|mm> <rpm> ...]\n");
  printf("                           Dong hoc thuan: chay TUYET DOI 1~4 khop "
         "cung dong,\n");
  printf("                           tu quy doi ty so truyen, in vi tri diem "
         "cuoi.\n");
  printf("                           q1(ID1)/q2(ID2)/q4(ID4) nhap do, q3(ID3) "
         "nhap mm.\n");
  printf("                           Servo ID2 phu thuoc link1: goc gui servo "
         "2 = q1 + q2.\n");
  printf("                           Dang cham Limit+/- thi tu choi chay khop "
         "do.\n");
  printf("                           vd: F 1 90 60 2 45 60 3 50 60 4 90 60\n");
  printf("  K <x> <y> <z> <phi> <rpm1> <rpm2> <rpm3> <rpm4>\n");
  printf("                           Dong hoc nghich: nhap vi tri (mm), phi "
         "(do), toc do 4 khop.\n");
  printf("                           Chon nghiem gan goc hien tai, tu doi dau "
         "q1/q2, chay nhu F.\n");
  printf("                           vd: K 300 100 150 0 60 60 60 60\n");
  printf("  PTP [C] <x0 y0 z0 phi0> <xf yf zf phif> <T>\n");
  printf(
      "                           Diem toi diem: nhap diem DAU va CUOI (giong "
      "run_plot p2p). Robot phai dang o\n");
  printf(
      "                           diem dau (lech <= 2 mm / 2 do), 4 khop cung "
      "toi dich sau T giay.\n");
  printf("                           C = chi kiem tra, khong chay. Bo diem dau "
         "(chi 5 so) = di tu vi tri hien tai.\n");
  printf(
      "                           vd: PTP C 385 0 151 0 300 100 80 0 4   roi "
      "  PTP 385 0 151 0 300 100 80 0 4\n");
  printf("  SEQ [C] <z_safe> <t_z> <t_xy> <x y z phi> [<x y z phi> ...]\n");
  printf(
      "                           Pick&Place nhieu diem: moi diem nang Z -> di "
      "ngang -> ha Z,\n");
  printf(
      "                           dung o moi diem. vd: SEQ C 110 1.5 5 385 0 "
      "110 0  -128 252 50 0\n");
  printf(
      "  TQ                       Trang thai quy dao dang chay / lan truoc\n");
  printf("  TEX [0|1]                1 = dung frame 0x80 (mac dinh), 0 = 0x34 "
         "(Acc/Dec cua driver)\n");
  printf("  P <1~4|ALL> ON|OFF       Kich relay (GPIO ESP32). Go P mot minh de "
         "xem trang thai\n");
  printf("                           vd: P 1 ON   P 3 OFF   P ALL OFF\n");
  printf("  X                        Go rieng X (khong can ID) = EMERGENCY "
         "STOP ca %d servo ngay\n",
         SERVO_COUNT);
  printf("  H                        Hien menu\n");
  printf("====================================================================="
         "=\n");
  printf("  vd: O 1 ON   O 2 OFF   O ALL ON   R 3 90 60   A 1 0 30   S ALL\n");
  printf("====================================================================="
         "=\n");
}

/* ============================================================================
 * [16] LENH NHOM: G <id> <goc> <rpm> [...]
 *
 * Nhieu servo cung luc, moi servo 1 goc, chay TUONG DOI.
 * Kiem tra het tham so truoc, chi gui khi tat ca hop le,
 * tranh truong hop servo dau da chay ma servo sau bi loi cu phap.
 * ============================================================================
 */

static void cmd_group(int argc, char **argv) {
  typedef struct {
    uint8_t id;
    int32_t pulse;
    uint32_t pps;
  } move_t;

  int count = argc / 3;

  if (argc < 3 || argc % 3 != 0 || count > SERVO_COUNT) {
    printf("Sai cu phap. vd: G 1 90 60 2 -45 30\n");
    return;
  }

  move_t moves[SERVO_COUNT];

  // --- Pha 1: doc + kiem tra + doi pulse/pps cho TAT CA servo (chua gui) ---
  for (int i = 0; i < count; i++) {
    bool all;
    float angle_deg;
    float speed_rpm;

    if (!parse_target(argv[i * 3], &moves[i].id, &all) || all ||
        !parse_float(argv[i * 3 + 1], &angle_deg) ||
        !parse_float(argv[i * 3 + 2], &speed_rpm)) {
      printf("Tham so sai o nhom %d: %s %s %s\n", i + 1, argv[i * 3],
             argv[i * 3 + 1], argv[i * 3 + 2]);
      return;
    }

    for (int k = 0; k < i; k++) {
      if (moves[k].id == moves[i].id) {
        printf("ID %u bi lap lai\n", moves[i].id);
        return;
      }
    }

    if (servo_convert(moves[i].id, angle_deg, speed_rpm, false, &moves[i].pulse,
                      &moves[i].pps) != ESP_OK) {
      return;
    }
  }

  // --- Pha 2: tat ca hop le -> gui lenh lan luot ---
  for (int i = 0; i < count; i++) {
    log_result("Quay tuong doi", moves[i].id,
               ezservo_move_inc_pos(moves[i].id, moves[i].pulse, moves[i].pps,
                                    SERVO_TIMEOUT_MS));
  }
}

/* ============================================================================
 * [16b] VE GOC 0: GH [rpm]
 * ============================================================================
 */

/*
 * robot_go_zero (lenh GH): chay TUYET DOI ca 4 khop ve goc 0.
 * Dung sau khi da tim Home / dat Z: goc 0 cua driver chinh la vi tri Home.
 * KHONG tim Home (khong doc Limit / Origin); chi la F 1 0 .. 2 0 .. 3 0 .. 4 0
 * .. nen dung CHUNG kiem tra, quy doi (servo2 = q1 + q2) va luu s_joint cua F.
 *   rpm > 0: dung 1 toc do (rpm dong co, giong F) cho ca 4 khop;
 *   rpm <= 0: dung toc do mac dinh tung khop s_home_default_rpm[].
 */
static esp_err_t robot_go_zero(double rpm) {
  char text[SERVO_COUNT * 3][16];
  char *argv[SERVO_COUNT * 3];

  for (int i = 0; i < SERVO_COUNT; i++) {
    double v = (rpm > 0.0) ? rpm : (double)s_home_default_rpm[i];

    snprintf(text[i * 3], sizeof(text[0]), "%u", s_servo_ids[i]);
    snprintf(text[i * 3 + 1], sizeof(text[0]), "0");
    snprintf(text[i * 3 + 2], sizeof(text[0]), "%.3f", v);
    argv[i * 3] = text[i * 3];
    argv[i * 3 + 1] = text[i * 3 + 1];
    argv[i * 3 + 2] = text[i * 3 + 2];
  }

  return cmd_fk_move(SERVO_COUNT * 3, argv);
}

/* ============================================================================
 * [16c] QUY DAO: PTP, SEQ, TQ, TEX  (logic o component traj_exec)
 *
 * Qt/main khong tinh quy dao: o day chi doc tham so tu dong lenh, goi
 * traj_exec_*. Diem dau luon la VI TRI THUC cua robot (doc encoder).
 * Cac lenh khac bi chan khi dang chay quy dao (xem handle_command).
 * ============================================================================
 */

// traj_exec goi sau moi doan chay xong de s_joint khop voi vi tri thuc
static void exec_store_joint(const robot_joint_state_t *servo_conv) {
  s_joint = *servo_conv;
}

static void traj_exec_setup(void) {
  traj_exec_cfg_t cfg = {0};

  for (int i = 0; i < SERVO_COUNT; i++) {
    cfg.ids[i] = s_servo_ids[i];
    cfg.gear[i] = s_gear_ratio[i];
    cfg.sign[i] = s_servo_sign[i];
  }

  cfg.pulse_per_rev = SERVO_PULSE_PER_REV;
  cfg.q3_mm_per_rev = Q3_MM_PER_REV;
  cfg.max_speed_pps = SERVO_MAX_SPEED_PPS;
  cfg.max_pulse = SERVO_MAX_PULSE;
  cfg.timeout_ms = SERVO_TIMEOUT_MS;
  cfg.on_joint = exec_store_joint;
  traj_config_init(&cfg.traj, &s_robot_ik_config);

  esp_err_t err = traj_exec_init(&cfg);

  if (err != ESP_OK) {
    ESP_LOGE(TAG, "traj_exec_init loi: %s", esp_err_to_name(err));
  }
}

// PTP [C] <x0 y0 z0 phi0> <xf yf zf phif> <T>   hoac   PTP [C] <xf yf zf phif>
// <T>
static void cmd_traj_ptp(int argc, char **argv) {
  bool check = false;

  if (argc > 0 && strcasecmp(argv[0], "C") == 0) {
    check = true;
    argc--;
    argv++;
  }

  float v[9];

  // 9 so: diem dau + diem cuoi + T.  5 so: chi diem cuoi, diem dau = hien tai
  if (argc != 9 && argc != 5) {
    printf("Cu phap: PTP [C] <x0> <y0> <z0> <phi0> <xf> <yf> <zf> <phif> <T>\n"
           "     hoac: PTP [C] <xf> <yf> <zf> <phif> <T>  (diem dau = vi tri "
           "hien tai)\n"
           "vd: PTP C 385 0 151 0 300 100 80 0 4\n");
    return;
  }

  for (int i = 0; i < argc; i++) {
    if (!parse_float(argv[i], &v[i])) {
      printf("Tham so sai: %s\n", argv[i]);
      return;
    }
  }

  esp_err_t err;

  if (argc == 9) {
    robot_ik_target_t p0 = {v[0], v[1], v[2], v[3]};
    robot_ik_target_t target = {v[4], v[5], v[6], v[7]};
    err = traj_exec_ptp2(&p0, &target, v[8], check);
  } else {
    robot_ik_target_t target = {v[0], v[1], v[2], v[3]};
    err = traj_exec_ptp(&target, v[4], check);
  }

  if (err == ESP_OK && !check) {
    printf(
        "[TRAJ] Bat dau PTP. X = dung khan cap, S = dung, TQ = trang thai\n");
  } else if (err != ESP_OK) {
    printf("PTP khong chay: %s\n", esp_err_to_name(err));
  }
}

// SEQ [C] <z_safe> <t_z> <t_xy> <x y z phi> [...]
static void cmd_traj_seq(int argc, char **argv) {
  bool check = false;

  if (argc > 0 && strcasecmp(argv[0], "C") == 0) {
    check = true;
    argc--;
    argv++;
  }

  int n = (argc - 3) / 4;

  if (argc < 7 || (argc - 3) % 4 != 0 || n > TRAJ_SEQ_MAX_POINTS - 1) {
    printf("Cu phap: SEQ [C] <z_safe> <t_z> <t_xy> <x y z phi> [<x y z phi> "
           "...]  (1~%d diem)\n",
           TRAJ_SEQ_MAX_POINTS - 1);
    return;
  }

  float head[3];

  for (int i = 0; i < 3; i++) {
    if (!parse_float(argv[i], &head[i])) {
      printf("Tham so sai: %s\n", argv[i]);
      return;
    }
  }

  static robot_ik_target_t pts[TRAJ_SEQ_MAX_POINTS];

  for (int p = 0; p < n; p++) {
    float c[4];

    for (int k = 0; k < 4; k++) {
      if (!parse_float(argv[3 + p * 4 + k], &c[k])) {
        printf("Tham so sai: %s\n", argv[3 + p * 4 + k]);
        return;
      }
    }

    pts[p] = (robot_ik_target_t){c[0], c[1], c[2], c[3]};
  }

  esp_err_t err = traj_exec_seq(pts, n, head[0], head[1], head[2], check);

  if (err == ESP_OK && !check) {
    printf(
        "[TRAJ] Bat dau SEQ. X = dung khan cap, S = dung, TQ = trang thai\n");
  } else if (err != ESP_OK) {
    printf("SEQ khong chay: %s\n", esp_err_to_name(err));
  }
}

// TEX [0|1]: chon frame gui lenh chay
static void cmd_traj_ex(int argc, char **argv) {
  if (argc == 1 && (strcmp(argv[0], "0") == 0 || strcmp(argv[0], "1") == 0)) {
    traj_exec_set_use_ex(argv[0][0] == '1');
  } else if (argc != 0) {
    printf("Cu phap: TEX [0|1]\n");
    return;
  }

  printf("TEX = %d (%s)\n", traj_exec_get_use_ex() ? 1 : 0,
         traj_exec_get_use_ex() ? "frame 0x80" : "frame 0x34");
}

/* ============================================================================
 * [17] XU LY 1 DONG LENH
 * ============================================================================
 */

// find_command: tim lenh trong s_commands theo ten (khong phan biet hoa thuong)
static const cmd_entry_t *find_command(const char *name) {
  for (size_t i = 0; i < CMD_COUNT; i++) {
    if (strcasecmp(name, s_commands[i].name) == 0) {
      return &s_commands[i];
    }
  }

  return NULL;
}

/*
 * handle_command: phan tich va thuc thi 1 dong lenh.
 *
 * Thu tu xu ly:
 *   1. Tach dong thanh cac token (argv).
 *   2. Lenh dac biet khong theo dang <LENH> <ID>:
 *        H          -> menu
 *        X (mot minh) -> dung khan cap CA 4 servo
 *        G          -> lenh nhom tuong doi
 *        F          -> dong hoc thuan
 *   3. Lenh trong bang s_commands: tim lenh, kiem tra so tham so, doc ID.
 *   4. ID don le -> goi handler 1 lan; ALL -> goi lan luot cho s_servo_ids[].
 */
static void handle_command(char *line) {
  // --- 1. Tach token ---
  char *argv[CMD_MAX_TOKENS];
  int argc = 0;
  char *save = NULL;

  for (char *tok = strtok_r(line, " \t", &save);
       tok != NULL && argc < CMD_MAX_TOKENS;
       tok = strtok_r(NULL, " \t", &save)) {
    argv[argc++] = tok;
  }

  if (argc == 0) {
    return;
  }

  // --- 2. Lenh dac biet ---
  if (strcasecmp(argv[0], "H") == 0) {
    print_menu();
    return;
  }

  // Dang chay quy dao PTP/SEQ: chi nhan lenh dung / xem trang thai
  if (traj_exec_busy() && strcasecmp(argv[0], "X") != 0 &&
      strcasecmp(argv[0], "S") != 0 && strcasecmp(argv[0], "TQ") != 0) {
    printf("Dang chay quy dao: chi nhan X (dung khan cap), S (dung), TQ "
           "(trang thai), H\n");
    return;
  }

  // Go "X" mot minh (khong can nhap ID/ALL) -> dung khan cap NGAY ca 4 servo
  if (strcasecmp(argv[0], "X") == 0 && argc == 1) {
    printf("!!! EMERGENCY STOP TAT CA %d SERVO !!!\n", SERVO_COUNT);
    traj_exec_abort(); // task quy dao khong gui them chang nao nua

    for (int i = 0; i < SERVO_COUNT; i++) {
      s_home_run[s_servo_ids[i]] = false;
      esp_err_t ret = ezservo_emergency_stop(s_servo_ids[i], SERVO_TIMEOUT_MS);
      log_result("EMERGENCY STOP", s_servo_ids[i], ret);
    }

    return;
  }

  if (strcasecmp(argv[0], "G") == 0) {
    cmd_group(argc - 1, argv + 1);
    return;
  }

  if (strcasecmp(argv[0], "F") == 0) {
    cmd_fk_move(argc - 1, argv + 1);
    return;
  }

  if (strcasecmp(argv[0], "P") == 0) {
    cmd_relay(argc - 1, argv + 1);
    return;
  }

  if (strcasecmp(argv[0], "K") == 0) {
    cmd_ik_move(argc - 1, argv + 1);
    return;
  }

  if (strcasecmp(argv[0], "PTP") == 0) {
    cmd_traj_ptp(argc - 1, argv + 1);
    return;
  }

  if (strcasecmp(argv[0], "SEQ") == 0) {
    cmd_traj_seq(argc - 1, argv + 1);
    return;
  }

  if (strcasecmp(argv[0], "TQ") == 0) {
    traj_exec_print_status();
    return;
  }
  // POS: doc encoder 4 servo -> dong hoc thuan -> in X Y Z hien tai
  if (strcasecmp(argv[0], "POS") == 0) {
    (void)cmd_read_pos();
    return;
  }
  if (strcasecmp(argv[0], "TEX") == 0) {
    cmd_traj_ex(argc - 1, argv + 1);
    return;
  }

  // GH [rpm]: chay tuyet doi ca 4 khop ve goc 0 (sau khi da dat Home / Z)
  if (strcasecmp(argv[0], "GH") == 0) {
    float rpm = 0.0f;

    if (argc > 2 ||
        (argc == 2 && (!parse_float(argv[1], &rpm) || rpm <= 0.0f))) {
      printf("Cu phap: GH [rpm]   (rpm > 0, bo trong = toc do mac dinh)\n");
      return;
    }

    esp_err_t err = robot_go_zero((double)rpm);

    if (err != ESP_OK) {
      printf("GH loi: %s\n", esp_err_to_name(err));
    }

    return;
  }

  // --- 3. Lenh trong bang s_commands ---
  const cmd_entry_t *cmd = find_command(argv[0]);

  if (cmd == NULL) {
    printf("Lenh khong hop le: %s (go H de xem menu)\n", argv[0]);
    return;
  }

  int nargs = argc - 2;

  if (argc < 2 || nargs < cmd->min_args || nargs > cmd->max_args) {
    printf("Sai cu phap: %s\n", cmd->usage);
    return;
  }

  uint8_t id;
  bool all;

  if (!parse_target(argv[1], &id, &all)) {
    printf("ID khong hop le: %s (0 ~ %d hoac ALL)\n", argv[1],
           EZSERVO_SLAVE_ID_MAX);
    return;
  }

  // --- 4a. ID don le ---
  if (!all) {
    log_result(cmd->title, id, cmd->handler(id, nargs, argv + 2));
    return;
  }

  // --- 4b. ALL: lan luot cho tung servo trong s_servo_ids ---
  for (int i = 0; i < SERVO_COUNT; i++) {
    esp_err_t ret = cmd->handler(s_servo_ids[i], nargs, argv + 2);

    log_result(cmd->title, s_servo_ids[i], ret);

    // Tham so sai thi cac ID sau cung sai, dung luon
    if (ret == ESP_ERR_INVALID_ARG) {
      break;
    }
  }
}

/* ============================================================================
 * [18] DOC 1 DONG TU MONITOR
 * ============================================================================
 */

/*
 * read_line: doc 1 dong tu monitor vao buf, ket thuc bang Enter.
 * Monitor khong tu hien ky tu dang go, nen ham nay in lai tung ky tu
 * nhan duoc va xu ly Backspace. Dong rong bi bo qua.
 */
static void read_line(char *buf, size_t size) {
  size_t len = 0;
  printf("> ");
  fflush(stdout);

  while (1) {
    int c = getchar();

    if (c == EOF) {
      clearerr(stdin); // chua co ky tu: xoa co EOF de lan sau doc lai duoc
      vTaskDelay(pdMS_TO_TICKS(10));
      continue;
    }

    // Enter
    if (c == '\r' || c == '\n') {
      if (len == 0) {
        continue;
      }

      buf[len] = '\0';

      printf("\n");

      return;
    }

    // Backspace
    if ((c == '\b' || c == 0x7F) && len > 0) {
      len--;

      printf("\b \b");
      fflush(stdout);

      continue;
    }

    // Ky tu in duoc
    if (isprint(c) && len < size - 1) {
      buf[len++] = (char)c;

      putchar(c);
      fflush(stdout);
    }
  }
}

/* ============================================================================
 * [19] app_main
 * ============================================================================
 */

void app_main(void) {
  /* =====================================
   * 0. CONSOLE UART0 CO BO DEM RX
   *
   * Dung bo dem 1024 byte de giu ky tu nhap tu monitor trong luc
   * vong lap dang xu ly lenh hoac cho doc tiep.
   * ===================================== */

  ESP_ERROR_CHECK(uart_driver_install(UART_NUM_0, 1024, 0, 0, NULL, 0));
  uart_vfs_dev_use_driver(UART_NUM_0);

  /* =====================================
   * 1. CAU HINH RS485
   * ===================================== */

  rs485_bus_config_t rs485_config = {.uart_port = UART_NUM_2,
                                     .tx_gpio_num = GPIO_NUM_17,
                                     .rx_gpio_num = GPIO_NUM_16,
                                     .de_re_gpio_num = GPIO_NUM_13,
                                     .tx_enable_level =
                                         0, // LOW = truyen, HIGH (3V3) = nhan
                                     .baud_rate = 115200};

  /* =====================================
   * 2. KHOI TAO RS485
   * ===================================== */

  esp_err_t ret = rs485_bus_init(&rs485_config);

  if (ret != ESP_OK) {
    ESP_LOGE(TAG, "Khoi tao RS485 that bai: %s", esp_err_to_name(ret));
    return;
  }

  ESP_LOGI(TAG, "Khoi tao RS485 thanh cong");

  relay_init();
  traj_exec_setup();

  /*
   * Khong tu bat servo khi khoi dong.
   */
  print_menu();

  /* =====================================
   * 3. VONG LAP NHAN LENH
   * ===================================== */

  char line[CMD_LINE_MAX];

  while (1) {
    read_line(line, sizeof(line));
    handle_command(line);
  }
}
