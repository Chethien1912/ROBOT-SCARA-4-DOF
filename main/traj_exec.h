/* ============================================================================
 * traj_exec.h - CHAY QUY DAO BAC 5 (CARTESIAN) TREN 4 SERVO
 *
 * Phan toan hoc nam trong component trajectory (traj.h, chay duoc tren host).
 * File nay la phan THUC THI: doc trang thai driver, kiem tra truoc khi chay,
 * task + state machine, gui lenh RS485, xac nhan toi dich, dung / loi.
 *
 * QUY TRINH:  hien tai -> P1 (T1) -> dung -> P1 -> P2 (T2) -> dung.
 *   Neu da o P1 (sai so <= TRAJ_ARRIVE_TOL) thi bo doan hien tai -> P1.
 *
 * CO CHE GUI LENH (dung cac frame trong manual Communication):
 *   - 0x34 PositionAbs: 1 lan / chang don dieu, toi vi tri cuoi chang.
 *   - 0x3A VelocityOverride: moi chu ky doi toc do theo van toc tham chieu.
 *   - 0x53 GetActualPos: moi chu ky doc vi tri thuc de bu sai so va canh bao.
 *   - 0x40 AxisStatus: kiem tra alarm / limit / servo ON dinh ky.
 *   KHONG gui lai 0x34 lien tuc (driver tra 0x85 khi motor dang chay).
 *   Day la co che suy ra tu manual, CHUA do tren robot that.
 *
 * KHONG co task doc limit lien tuc: chi doc status ben trong task quy dao,
 * vao dung chu ky cua no (qua mutex giao dich RS485).
 * ============================================================================
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "traj.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---- Hang so (gia tri khoi dau BAO THU, chua do tren robot) ---- */
#define TRAJ_ARRIVE_TOL 0.5          // sai so toi dich: mm va do (moi truc / vi tri)
#define TRAJ_TRACK_ABORT 6.0         // sai so bam > nay [do / mm tai truc ra] -> dung
#define TRAJ_FEEDBACK_KP 1.0         // [pulse/s tren moi pulse sai], 0 = tat bu sai so
#define TRAJ_PERIOD_MIN_MS 20        // chu ky toi thieu
#define TRAJ_PERIOD_MAX_MS 200       // bus cham hon -> tu choi
#define TRAJ_MIN_CYCLES 10           // moi doan phai co it nhat chung nay chu ky
#define TRAJ_BUS_TIMEOUT_MS 60       // timeout moi giao dich trong vong chay
#define TRAJ_BUS_FAIL_MAX 3          // so lan doc loi lien tiep truoc khi dung
#define TRAJ_SETTLE_MIN_S 2.0        // thoi gian toi da cho toi dich sau khi het T
#define TRAJ_CART_ABORT_MM 20.0      // sai so Cartesian (FK encoder vs FK tham chieu) > nay -> dung
#define TRAJ_CART_ABORT_DEG 20.0     // sai so phi > nay -> dung

typedef enum {
  TRAJ_ST_IDLE = 0,
  TRAJ_ST_APPROACH_P1,
  TRAJ_ST_MOVE_P1_P2,
  TRAJ_ST_DONE,
  TRAJ_ST_STOPPED,
  TRAJ_ST_ERROR,
} traj_state_t;

typedef struct {
  double p1[4]; // x y z phi (mm, mm, mm, do)
  double p2[4];
  double t1;    // s, hien tai -> P1
  double t2;    // s, P1 -> P2
} traj_request_t;

// Ket qua kiem tra truoc khi chay (dry-run hoac start)
typedef struct {
  char reason[16];  // "ok" hoac ma loi ngan (xem traj_exec.c)
  char detail[200]; // mo ta de doc
  bool approach_skipped;
  bool approach_joint;    // doan 0 la noi suy KHOP (thoat ky di), khong phai duong thang
  double drv_max_pps[4];  // Axis Max Speed doc tu driver (parameter 1)
  uint32_t drv_acc_ms[4]; // Axis Acc Time (parameter 3)
  uint32_t drv_dec_ms[4]; // Axis Dec Time (parameter 4)
  double suggest_T[2];    // >0: T nho nhat thu duoc de doan do dat kiem tra (T cua ban KHONG bi doi)
  double start_pose[4];   // vi tri bat dau tinh tu 0x53 (khong phai lenh cu)
  double bus_round_ms;    // thoi gian doc 4 truc (0x53) do duoc
  uint32_t period_ms;     // chu ky chon
  bool seg_valid[2];      // [0] hien tai->P1, [1] P1->P2
  double peak_pps[2][4];  // toc do dinh [pps] moi truc
  double peak_acc[2][4];  // gia toc dinh [pps/s]
  int stages[2][4];       // so chang don dieu moi truc
} traj_plan_info_t;

typedef struct {
  traj_state_t state;
  int segment;            // 0 = hien tai->P1, 1 = P1->P2, -1 = khong chay
  bool approach_skipped;
  double seg_time;        // [s] da troi qua trong doan
  double seg_T;           // [s] thoi gian doan
  double progress;        // 0..1 theo thoi gian tham chieu cua cac doan phai chay
  uint32_t period_ms;
  uint32_t cycles;
  uint32_t overruns;      // so chu ky xu ly lau hon chu ky
  double max_late_ms;
  double max_track[4];    // sai so bam lon nhat moi truc [do / mm tai truc ra]
  double max_cart_mm;     // sai so Cartesian lon nhat (FK(encoder) - FK(tham chieu)) [mm]
  double max_cart_deg;    // sai so phi lon nhat [do]
  uint32_t refusals;      // so lan 0x3A bi driver tu choi
  uint32_t restarts;      // so lan khoi dong lai chang (0x34) vi motor khong chay / dung som
  char reason[16];        // ma loi (rong khi khong loi)
  char detail[120];
} traj_status_t;

/*
 * traj_exec_start: kiem tra truoc, neu dat va khong dry_run thi tao task chay.
 *   info: ket qua kiem tra / ly do tu choi (luon duoc ghi neu khac NULL).
 * Tra ve:
 *   ESP_OK                  dat (dry_run: chi kiem tra; khong: task da chay)
 *   ESP_ERR_INVALID_ARG     tham so sai (NaN, T <= 0 ...)
 *   ESP_ERR_INVALID_STATE   dang chay quy dao / dang Home / servo OFF / alarm /
 *                           limit / dang chay
 *   ESP_ERR_TIMEOUT / ...   loi RS485 khi doc trang thai
 *   ESP_FAIL                quy dao bi tu choi (ngoai tam, gioi han, ky di,
 *                           qua nhanh...): xem info->reason va info->detail
 */
esp_err_t traj_exec_start(const traj_request_t *req, bool dry_run,
                          traj_plan_info_t *info);

// Huy quy dao va dung 4 truc: emergency = true -> 0x32, false -> 0x31
void traj_exec_cancel(bool emergency);

// true khi dang chay (APPROACH_P1 / MOVE_P1_P2): cac lenh chuyen dong khac bi chan
bool traj_exec_busy(void);

void traj_exec_get_status(traj_status_t *out);
const char *traj_exec_state_name(traj_state_t state);

/*
 * traj_exec_cmd_text: lenh text Q (xem main.c print_menu).
 *   Q <x1> <y1> <z1> <phi1> <x2> <y2> <z2> <phi2> <T1> <T2>   chay
 *   Q C <10 so>                                               chi kiem tra
 *   Q ?                                                       trang thai
 *   Q LOG                                                     xem nhat ky lan chay truoc
 */
void traj_exec_cmd_text(int argc, char **argv);

#ifdef __cplusplus
}
#endif
