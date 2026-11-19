/* ============================================================================
 * robot_ctrl.h - CAC HAM DIEU KHIEN ROBOT DUNG CHUNG (main.c -> json_api.c)
 *
 * Toan bo logic robot (quy doi ty so truyen, dong hoc, tim Home, Limit...)
 * nam trong main.c. File nay chi "mo cua" cac ham do cho json_api.c goi,
 * de lenh JSON va lenh text tren monitor dung CHUNG 1 logic, khong viet lai.
 * ============================================================================
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "robot_fk.h"
#include "traj.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---- Hang so dung chung ---- */

#define SERVO_COUNT 4        // So khop = so driver (ID 1..4)
#define SERVO_TIMEOUT_MS 200 // Thoi gian cho phan hoi moi lenh RS485
#define RELAY_COUNT 4        // So relay GPIO cua ESP32
#define ROBOT_MAX_PULSE 134217727 // Gioi han vi tri driver [pulse] (manual tr. 31)

// ID cua 4 driver theo thu tu khop q1..q4 (dung cho "ALL")
extern const uint8_t s_servo_ids[SERVO_COUNT];

/* ---- Lenh theo tung ID (giong lenh text O S X Z J E) ----
 * argv chi chua cac tham so phia sau ID, vd cmd_servo(1, 1, {"ON"}). */

esp_err_t cmd_servo(uint8_t id, int argc, char **argv);
esp_err_t cmd_stop(uint8_t id, int argc, char **argv);
esp_err_t cmd_estop(uint8_t id, int argc, char **argv);
esp_err_t cmd_zero(uint8_t id, int argc, char **argv);
esp_err_t cmd_jog(uint8_t id, int argc, char **argv);
esp_err_t cmd_alarm_reset(uint8_t id, int argc, char **argv);

/* ---- Dong hoc (giong lenh text F, K) ----
 * argv giong lenh text: F = {id, goc, rpm}*N ; K = {x,y,z,phi,rpm1..rpm4}.
 * Tra ESP_OK neu chay du; loi dau tien neu co khop loi;
 * ESP_ERR_INVALID_ARG neu tham so sai; K tra ESP_ERR_NOT_FOUND neu khong co
 * nghiem. */

esp_err_t cmd_fk_move(int argc, char **argv);
esp_err_t cmd_ik_move(int argc, char **argv);

/* ---- Tim Home (giong lenh text N) ----
 * dir: "+" / "-" ; NULL = dung chieu mac dinh cua khop (main.c muc [2.3]).
 * rpm: <= 0 = dung toc do mac dinh cua khop.
 * ESP_OK = da tao task tim Home (chua xong). Khi xong, json_api_event_home_done()
 * duoc goi de bao ve phia UI. */

esp_err_t robot_home(uint8_t id, const char *dir, float rpm);

// true neu ID do dang tim Home
bool robot_is_homing(uint8_t id);

/* ---- Trang thai khop va dong hoc thuan ---- */

/*
 * robot_fk_get: lay goc khop va vi tri diem cuoi tinh bang FK.
 *   joint : goc LENH gan nhat (KHONG phai encoder), tra theo quy uoc NHAP
 *           (cung quy uoc voi so nhap vao lenh F / so IK tra ve): da dao lai
 *           dau q1, q2 so voi gia tri luu noi bo (s_joint).
 *   result: X Y Z tinh bang FK, cung ham voi print_fk() nen ra cung ket qua.
 */
esp_err_t robot_fk_get(robot_joint_state_t *joint, robot_fk_result_t *result);

/*
 * robot_go_zero: chay TUYET DOI ca 4 khop ve goc 0 (lenh GH / JSON go_home).
 * rpm > 0: 1 toc do cho ca 4 khop; rpm <= 0: toc do mac dinh tung khop.
 * Khong tim Home. Tra loi dau tien cua cmd_fk_move.
 */
esp_err_t robot_go_zero(double rpm);

// robot_joint_zero: dat goc khop da luu cua ID ve 0 (sau lenh set_zero)
void robot_joint_zero(uint8_t id);

/*
 * robot_traj_config: hinh hoc / ty so / dau / xung-vong DUNG CHUNG voi FK, IK,
 * servo_convert trong main.c (cho component trajectory va traj_exec.c).
 */
const traj_robot_t *robot_traj_config(void);

/*
 * robot_joint_store_hand: ghi goc khop (quy uoc NHAP / hand) vao s_joint, dung
 * khi quy dao ket thuc de s_joint theo vi tri THUC (0x53) thay vi lenh cu.
 */
void robot_joint_store_hand(const robot_joint_state_t *hand);

/* ---- Relay (GPIO ESP32, khong qua RS485) ---- */

void relay_set(int idx, bool on); // idx 0..RELAY_COUNT-1
bool relay_get(int idx);

#ifdef __cplusplus
}
#endif
