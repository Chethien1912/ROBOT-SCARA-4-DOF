#ifndef TRAJ_EXEC_H
#define TRAJ_EXEC_H

/*
 * Chay quy dao len robot that - CACH A: "driver tu chay".
 *
 *   - Moi chang (stage) cua quy dao la 1 lenh chay tuyet doi cho moi truc
 *     (frame 0x80 co thoi gian tang/giam toc, hoac 0x34), gui MOT LAN.
 *   - Ca 4 truc dung chung 1 thoi gian chang T, tang/giam toc ta nhu nhau:
 *         toc do truc i = |delta_pulse_i| / (T - ta)
 *     nen cac truc cung bat dau, cung den dich, duong di trong khong gian khop
 *     giong ke hoach (duong thang trong khong gian khop, profile hinh thang).
 *   - KHONG co vong lap thoi gian thuc: task chi doi driver chay xong (poll
 *     co MOTIONING 0x40 moi ~20 ms) roi gui chang ke tiep. Sai so thoi gian
 *     do RS485/FreeRTOS chi anh huong den thoi diem BAT DAU chang, khong tich
 *     luy trong chang.
 *   - Diem dau luon la VI TRI THUC (doc 0x53), khong phai vi tri nguoi dung gia
 *     dinh, nen chay tiep duoc tu bat ky tu the nao trong vung lam viec.
 *
 * Quy uoc dau/ty so truyen/dong hoc lay tu cau hinh do main.c truyen vao
 * (traj_exec_init), module nay KHONG tu y doi.
 */

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "robot_fk.h"
#include "robot_ik.h"
#include "traj.h"

#ifdef __cplusplus
extern "C" {
#endif

#define TRAJ_EXEC_AXES 4

typedef struct {
  uint8_t ids[TRAJ_EXEC_AXES];   // ID driver cua q1..q4
  double gear[TRAJ_EXEC_AXES];   // Ty so truyen dong co -> truc ra
  double sign[TRAJ_EXEC_AXES];   // servo = tay * sign (tay: quy uoc tinh tay)
  double pulse_per_rev;          // Xung / vong dong co (tham so 0 driver)
  double q3_mm_per_rev;          // mm / vong truc vitme (q3)
  uint32_t max_speed_pps;        // Gioi han toc do (manual: 500000)
  int32_t max_pulse;             // Gioi han vi tri (manual: 134217727)
  uint32_t timeout_ms;           // Timeout 1 giao dich RS485
  traj_config_t traj;            // Hinh hoc + vung chet cho thu vien quy dao
  /* Goi sau moi chang chay xong: cap nhat trang thai khop theo QUY UOC SERVO
   * (q1,q2 da nhan dau; q2 la goc khop, KHONG phai goc gui servo 2). Co the NULL. */
  void (*on_joint)(const robot_joint_state_t *servo_conv);
} traj_exec_cfg_t;

/** @brief Luu cau hinh (copy). Goi 1 lan sau khi khoi tao RS485. */
esp_err_t traj_exec_init(const traj_exec_cfg_t *cfg);

/**
 * @brief Chay diem-toi-diem: tu VI TRI HIEN TAI (FK cua encoder) toi target
 *        trong T giay.
 *
 * @param check_only true: chi lap ke hoach + kiem tra toc do/gioi han, in bao
 *                   cao, KHONG chay motor.
 * @return ESP_OK: da chay (task chay nen, xem traj_exec_busy) hoac kiem tra
 *         dat. Loi: ESP_ERR_INVALID_STATE (dang chay / servo chua san sang),
 *         ESP_ERR_NOT_FOUND (IK khong co nghiem), ESP_ERR_INVALID_ARG (vuot
 *         toc do, T qua ngan, tham so sai).
 */
esp_err_t traj_exec_ptp(const robot_ik_target_t *target, double T,
                        bool check_only);

/**
 * @brief Nhu traj_exec_ptp nhung nguoi dung nhap ca diem dau p0 (giong
 *        run_plot.sh p2p --P0 ... --Pf ...). Robot PHAI dang o p0 (lech
 *        <= 2 mm, 2 do, doc tu encoder), neu khong tra ESP_ERR_INVALID_STATE
 *        va khong chay. Quy dao tinh tu p0 nen trung voi bieu do.
 */
esp_err_t traj_exec_ptp2(const robot_ik_target_t *p0,
                         const robot_ik_target_t *target, double T,
                         bool check_only);

/**
 * @brief Chay chuoi diem kieu Pick&Place (giong MultiPoint_Sequencer): tu
 *        vi tri hien tai, lan luot toi pts[0..n-1]; moi cap diem 3 chang
 *        (nang Z len z_safe - t_z, di ngang - t_xy, ha Z - t_z), dung tai
 *        moi diem. z_safe phai >= z cua vi tri hien tai va moi diem.
 *
 * @param n  1 ~ TRAJ_SEQ_MAX_POINTS - 1
 */
esp_err_t traj_exec_seq(const robot_ik_target_t *pts, int n, double z_safe,
                        double t_z, double t_xy, bool check_only);

/** @brief Yeu cau dung: task dung 4 truc (co giam toc) va bo cac chang con lai. */
void traj_exec_abort(void);

/** @brief true khi task quy dao dang chay. */
bool traj_exec_busy(void);

typedef enum {
  TRAJ_EXEC_NEVER = 0, // Chua chay lan nao
  TRAJ_EXEC_RUNNING,
  TRAJ_EXEC_DONE,      // Xong, den dich dung sai so
  TRAJ_EXEC_FAILED,    // Loi (alarm, limit, mat giao tiep, chua den dich...)
  TRAJ_EXEC_ABORTED    // Bi dung boi nguoi dung (X / S)
} traj_exec_state_t;

/** @brief Trang thai lan chay gan nhat. */
traj_exec_state_t traj_exec_state(void);

/** @brief Thong diep ket qua / loi cua lan chay gan nhat (chuoi tinh). */
const char *traj_exec_last_message(void);

/** @brief In trang thai: dang chay chang may / ket qua lan chay truoc. */
void traj_exec_print_status(void);

/**
 * @brief true (mac dinh): dung frame 0x80 gui thoi gian tang/giam toc.
 *        false: dung 0x34, thoi gian tang/giam toc la tham so 3/4 luu trong
 *        driver (doc luc bat dau), dung khi driver khong nhan 0x80.
 */
void traj_exec_set_use_ex(bool use_ex);
bool traj_exec_get_use_ex(void);

/* ---- Ham tinh thuan (khong phu thuoc phan cung, co test tren PC) ---- */

typedef struct {
  uint32_t speed_pps;
  uint16_t acc_ms;
  bool over_limit;  // speed_pps > vmax
  bool acc_too_long; // che do fixed_acc: ta lon hon gioi han theo toc do cua driver
} traj_exec_profile_t;

/**
 * @brief Toc do + thoi gian tang/giam toc cho 1 truc di d_pulse trong T giay.
 *
 * Profile hinh thang doi xung: T = d/v + ta  ->  v = d / (T - ta).
 * ta mac dinh T/4, bi giam neu vuot gioi han "thoi gian tang toc toi da theo
 * toc do" cua driver (manual Text, tham so 3: 10000 pps -> 356 ms,
 * 400000 pps -> 14316 ms, nghia la ta <= ~0.0355 ms * toc do [pps]; module
 * lay 80% gia tri nay de co du phong).
 *
 * @param fixed_acc_ms 0: tinh tu dong. >0: dung dung gia tri nay (che do 0x34,
 *                     ta lay tu tham so driver); can ta <= T/2.
 * @return ESP_ERR_INVALID_ARG neu T <= 0 hoac fixed_acc_ms > T/2.
 */
esp_err_t traj_exec_calc_profile(double d_pulse, double T, uint32_t vmax,
                                 uint32_t fixed_acc_ms,
                                 traj_exec_profile_t *out);

/** @brief T toi thieu (giay) de truc di d_pulse khong vuot vmax (ta = T/4). */
double traj_exec_min_time(double d_pulse, uint32_t vmax);

#ifdef __cplusplus
}
#endif

#endif // TRAJ_EXEC_H
