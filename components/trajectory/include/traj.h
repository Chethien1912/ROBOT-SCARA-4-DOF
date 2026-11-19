/* ============================================================================
 * traj.h - QUY HOACH QUY DAO CARTESIAN BAC 5 (THUAN TOAN HOC)
 *
 * Component nay KHONG goi driver / RS485 / FreeRTOS. Chi co:
 *   [1] Da thuc bac 5 va quy dao 1 doan thang Pa -> Pb (x, y, z, phi)
 *   [2] Quy doi khop <-> truc servo <-> pulse (dung chung cau hinh voi main.c)
 *   [3] IK bam nhanh lien tuc (giu 1 nhanh nghiem suot doan)
 *   [4] Kiem tra truoc khi chay (gioi han khop, ky di, toc do, gia toc,
 *       pulse, tinh don dieu cua tung truc)
 * nen test duoc tren may tinh (components/trajectory/test_host).
 *
 * ----------------------------------------------------------------------------
 * QUY UOC
 *   - Don vi: x, y, z, q3 = mm ; phi, q1, q2, q4 = do ; thoi gian = giay.
 *   - Khop "hand" = quy uoc TINH TAY cua IK / FK (robot_ik.h / robot_fk.h):
 *       phi = q1 + q2 + q4  (suy ra tu q4 = phi - q1 - q2 trong robot_ik.c)
 *   - Khop "servo" = hand * sign[] (sign = FK_SIGN_Q1..Q4 trong main.c).
 *   - "drive" = gia tri O TRUC RA gui cho tung driver (ID1..ID4):
 *       drive[0] = q1_servo
 *       drive[1] = q1_servo + q2_servo      (servo 2 phu thuoc link 1)
 *       drive[2] = q3_servo (mm)
 *       drive[3] = q4_servo
 *     Van toc / gia toc cua motor dung CUNG phep bien doi tuyen tinh nay.
 *   - pulse = drive -> goc motor (* ty so truyen; q3 qua vitme) ->
 *     * pulse_per_rev / 360. Dung dung cong thuc joint_value_to_motor_deg +
 *     servo_convert cua main.c.
 *
 * QUY DAO (moi doan, thoi gian T > 0, u = (t - t_start) / T):
 *   s   = 10u^3 - 15u^4 + 6u^5
 *   sd  = (30u^2 - 60u^3 + 30u^4) / T
 *   sdd = (60u - 180u^2 + 120u^3) / T^2
 *   P_ref = Pa + s*(Pb-Pa) ; V_ref = sd*(Pb-Pa) ; A_ref = sdd*(Pb-Pa)
 *   Dung CHUNG s cho x, y, z, phi (XYZ nam tren doan thang).
 *   Truoc doan: Pa, V = A = 0. Sau doan: Pb, V = A = 0.
 * ============================================================================
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "robot_fk.h"
#include "robot_ik.h"

#ifdef __cplusplus
extern "C" {
#endif

#define TRAJ_AXES 4        // 4 truc = driver ID1..ID4
#define TRAJ_MAX_STAGES 3  // toi da 2 lan dao chieu / truc (3 chang don dieu)
#define TRAJ_T_MAX_S 600.0 // thoi gian 1 doan toi da (chong nhap sai don vi)

/* Hang so kiem tra (co the chinh, gia tri khoi dau BAO THU, chua do tren robot) */
#define TRAJ_MIN_SIN_Q2 0.05           // |sin q2| < nay: gan ky di (q2 ~ 2.9 do)
#define TRAJ_MAX_JUMP 10.0             // nhay khop giua 2 mau lien tiep (do / mm)
#define TRAJ_OVERRIDE_MIN_PPS 31.0     // 0x3A: toc do moi phai > 30 pps
#define TRAJ_SLOW_AXIS_PPS 62.0        // dinh toc do < nay: truc "cham", chay 1 lan
#define TRAJ_REVERSAL_HYST_PULSE 2.0   // dao chieu nho hon nay coi la nhieu so
#define TRAJ_CHECK_MIN_SAMPLES 100
#define TRAJ_CHECK_MAX_SAMPLES 2000
#define TRAJ_CHECK_DT_S 0.02           // mat do mau theo thoi gian
#define TRAJ_CHECK_STEP_MM 2.0         // buoc Cartesian toi da giua 2 mau o toc do dinh
#define TRAJ_CHECK_STEP_DEG 1.0        // buoc phi toi da giua 2 mau o toc do dinh

/* ---- [1] Da thuc va doan thang ---- */

typedef struct {
  double x, y, z, phi;
} traj_pose_t;

/*
 * Loai doan:
 *   TRAJ_SEG_CARTESIAN: duong thang Cartesian pa -> pb (mac dinh, quintic).
 *   TRAJ_SEG_JOINT:     noi suy quintic TRONG KHONG GIAN KHOP qa -> qb
 *                       (q(t) = qa + s(t) (qb - qa)). Chi dung de THOAT KHOI
 *                       DIEM KY DI (vd Home): khong can nghich Jacobian nen khong
 *                       bi ky di. pa / pb la FK(qa) / FK(qb) chi de tinh do dai.
 */
typedef enum {
  TRAJ_SEG_CARTESIAN = 0,
  TRAJ_SEG_JOINT,
} traj_seg_kind_t;

typedef struct {
  traj_pose_t pa, pb;
  double T;
  traj_seg_kind_t kind;
  robot_joint_state_t qa, qb; // chi dung khi kind == TRAJ_SEG_JOINT (hand)
} traj_segment_t;

typedef struct {
  traj_pose_t p, v, a; // vi tri, van toc, gia toc tham chieu
  double s, sd, sdd;   // da thuc bac 5
} traj_ref_t;

// Tinh s, sd, sdd tai u (u ngoai [0,1] -> 0,0,0 hoac 1,0,0)
void traj_quintic(double u, double T, double *s, double *sd, double *sdd);

// Tao doan: tu choi NaN/Inf, T <= 0, T > TRAJ_T_MAX_S. ESP_ERR_INVALID_ARG.
esp_err_t traj_segment_init(traj_segment_t *seg, const traj_pose_t *pa,
                            const traj_pose_t *pb, double T);

// t = thoi gian tinh tu luc bat dau doan (co the < 0 hoac > T)
void traj_segment_eval(const traj_segment_t *seg, double t, traj_ref_t *ref);

// Lay diem Pa + s*(Pb-Pa) tren doan (s ngoai [0,1] van noi suy tuyen tinh)
void traj_segment_point(const traj_segment_t *seg, double s, traj_pose_t *p);

/* ---- [2] Quy doi khop / truc / pulse ---- */

typedef struct {
  robot_ik_config_t ik;     // hinh hoc (cung nguon voi FK/IK trong main.c)
  double sign[TRAJ_AXES];   // hand -> servo (FK_SIGN_Q1..Q4)
  double gear[TRAJ_AXES];   // ty so truyen motor -> truc ra
  double q3_mm_per_rev;     // mm / vong truc vitme (truc ra)
  double pulse_per_rev;     // phai trung parameter 0 cua driver
} traj_robot_t;

// Gioi han THUC cua tung driver (doc tu parameter 1, 3, 4 luc bat dau)
typedef struct {
  double max_pps[TRAJ_AXES];  // Axis Max Speed [pps]
  double acc_pps2[TRAJ_AXES]; // gia toc toi da = max_pps / Axis Acc Time [pps/s]
  double max_pulse;           // |pulse| toi da (manual tr. 31)
} traj_limits_t;

void traj_hand_to_drive(const traj_robot_t *r, const robot_joint_state_t *hand,
                        double drive[TRAJ_AXES]);
void traj_drive_to_hand(const traj_robot_t *r, const double drive[TRAJ_AXES],
                        robot_joint_state_t *hand);
double traj_drive_to_pulse(const traj_robot_t *r, int axis, double drive);
double traj_pulse_to_drive(const traj_robot_t *r, int axis, double pulse);

// Vi tri tool tu khop hand: FK cho x,y,z; phi = q1 + q2 + q4
esp_err_t traj_pose_from_joint(const traj_robot_t *r,
                               const robot_joint_state_t *hand, traj_pose_t *p);

/*
 * traj_segment_init_joint: doan quintic trong khong gian khop qa -> qb (hand).
 * Tu choi NaN/Inf, T khong hop le, hoac FK that bai. Kiem tra gioi han khop /
 * toc do / gia toc do traj_check_segment lam (cung bo kiem tra nhu doan Cartesian).
 */
esp_err_t traj_segment_init_joint(traj_segment_t *seg, const traj_robot_t *r,
                                  const robot_joint_state_t *qa,
                                  const robot_joint_state_t *qb, double T);

/* ---- [3] IK lien tuc ---- */

/*
 * traj_ik_follow: giai IK tai pose, CHON NGHIEM theo nhanh.
 *   *branch = +1 / -1: giu nhanh co q2 >= 0 / q2 < 0 (INVALID_STATE neu nhanh
 *             do khong con nghiem hop le)
 *   *branch = 0      : chon nghiem GAN prev nhat (prev == NULL: nghiem dau)
 *                      roi ghi lai nhanh vao *branch.
 * Co prev thi q1, q2, q4 duoc cuon +-360 do ve gan prev (tranh nhay do atan2),
 * roi kiem tra lai gioi han khop. KHONG kep goc de ep chay.
 * Tra ESP_ERR_NOT_FOUND: ngoai tam voi hoac vuot gioi han khop.
 */
esp_err_t traj_ik_follow(const robot_ik_config_t *ik, const traj_pose_t *pose,
                         const robot_joint_state_t *prev, int *branch,
                         robot_joint_state_t *q);

/* ---- [4] Tham chieu khop + kiem tra ---- */

typedef struct {
  robot_joint_state_t q;      // hand
  double pulse[TRAJ_AXES];    // vi tri tham chieu [pulse] (chua lam tron)
  double pps[TRAJ_AXES];      // van toc tham chieu co dau [pulse/s]
  double sin_q2;
} traj_joint_ref_t;

/*
 * traj_joint_ref: vi tri + van toc khop tham chieu tai thoi diem t cua doan.
 * Van toc = d(pulse)/ds * sd, d/ds tinh bang sai phan trung tam cua IK
 * (cung nhanh, h = 1e-3 theo s). Gan ky di dao ham lon -> bi kiem tra toc do
 * bat. *branch / prev nhu traj_ik_follow.
 * Doan TRAJ_SEG_JOINT: q noi suy truc tiep, khong dung IK (branch, prev bo qua).
 */
esp_err_t traj_joint_ref(const traj_robot_t *r, const traj_segment_t *seg,
                         double t, const robot_joint_state_t *prev,
                         int *branch, traj_joint_ref_t *out);

typedef enum {
  TRAJ_OK = 0,
  TRAJ_ERR_INPUT,       // du lieu / cau hinh khong hop le
  TRAJ_ERR_START_IK,    // diem dau khong voi toi duoc / vuot gioi han khop
  TRAJ_ERR_PATH_IK,     // 1 diem tren duong di khong voi toi / vuot gioi han
  TRAJ_ERR_BRANCH,      // nhanh nghiem bi mat giua duong
  TRAJ_ERR_JUMP,        // khop nhay bat thuong giua 2 mau
  TRAJ_ERR_SINGULAR,    // gan ky di (|sin q2| nho)
  TRAJ_ERR_PULSE_RANGE, // pulse vuot gioi han driver
  TRAJ_ERR_SPEED,       // toc do truc vuot Axis Max Speed
  TRAJ_ERR_ACCEL,       // gia toc truc vuot kha nang tang toc cua driver
  TRAJ_ERR_REVERSALS,   // truc dao chieu qua nhieu lan
} traj_reason_t;

typedef struct {
  traj_reason_t reason;
  double fail_u;    // vi tri (u = t/T) cua mau gay loi
  int fail_axis;    // truc (0..3) neu loi theo truc, -1 neu khong
  int n_samples;    // so mau da kiem tra
  double max_cart_step_mm;
  double min_abs_sin_q2;
  int branch;       // nhanh da dung (+1 / -1)
  robot_joint_state_t q_start, q_end; // hand
  double pulse_start[TRAJ_AXES], pulse_end[TRAJ_AXES];
  double peak_pps[TRAJ_AXES], peak_acc[TRAJ_AXES];
  bool moves[TRAJ_AXES]; // truc co chay (>= 1 pulse)
  bool slow[TRAJ_AXES];  // truc cham: chay 1 lan toc do trung binh, khong override
  int stages[TRAJ_AXES]; // so chang don dieu (1 = khong dao chieu)
  double stage_end_pulse[TRAJ_AXES][TRAJ_MAX_STAGES];
  double stage_end_t[TRAJ_AXES][TRAJ_MAX_STAGES]; // thoi diem (s) toi cuc tri
} traj_check_t;

/*
 * traj_check_segment: kiem tra TOAN DOAN bang lay mau (khong chi 2 dau).
 *   Do phan giai: N = max(100, T/0.02, 1.875*L/2mm, 1.875*|dphi|/1do), toi da
 *   2000 mau deu theo thoi gian. Giua 2 mau KHONG kiem tra; khop la ham tron
 *   nen sai lech gioi han giua 2 mau rat nho nhung KHONG bang 0.
 *   Van toc / gia toc truc = sai phan tren cac mau (backward difference cho gia
 *   toc), khong phai dao ham giai tich.
 *   q_start: khop hand thuc te luc bat dau (NULL = dung nghiem dau cua IK(Pa)).
 * Tra ESP_OK khi out->reason == TRAJ_OK; ESP_FAIL khi bi tu choi (xem reason).
 */
esp_err_t traj_check_segment(const traj_robot_t *r, const traj_limits_t *lim,
                             const traj_segment_t *seg,
                             const robot_joint_state_t *q_start,
                             traj_check_t *out);

const char *traj_reason_str(traj_reason_t reason);

#ifdef __cplusplus
}
#endif
