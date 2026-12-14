#ifndef TRAJ_H
#define TRAJ_H

#include "esp_err.h"
#include "robot_fk.h"
#include "robot_ik.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// Gioi han ban kinh vung lam viec ngang XY (mm)
#define TRAJ_DEFAULT_R_MIN_MM 35.0
#define TRAJ_DEFAULT_R_MAX_MM 385.0

// So diem toi da (ke ca Home) cua bo dieu phoi nhieu diem. Co the dinh nghia
// lai truoc khi include traj.h neu can nhieu diem hon (moi diem them 3 chang,
// ~340 byte RAM trong traj_seq_t).
#ifndef TRAJ_SEQ_MAX_POINTS
#define TRAJ_SEQ_MAX_POINTS 16
#endif
#define TRAJ_SEQ_MAX_STAGES (3 * (TRAJ_SEQ_MAX_POINTS - 1))

// Cau hinh hinh hoc cho bo quy hoach quy dao
typedef struct {
  robot_ik_config_t geom; // l0, l1, l2, l3, k (mm)
  double r_min;           // Ban kinh vung chet o tam (mm), mac dinh 35.0
  double r_max;           // Ban kinh tam voi toi da (mm), mac dinh 385.0
} traj_config_t;

// Trang thai ke hoach quy dao 1 chang P0 -> Pf (quy uoc tinh tay / hand
// convention)
typedef struct {
  bool valid;
  bool use_mid;
  double duration;             // Tong thoi gian chang T (giay)
  robot_joint_state_t q_start; // Goc khop bat dau (deg, deg, mm, deg)
  robot_joint_state_t
      q_mid; // Diem trung gian duoi tay q2=0 (neu use_mid == true)
  robot_joint_state_t q_end; // Goc khop ket thuc (deg, deg, mm, deg)
} traj_plan_t;

// Ket qua noi suy tai thoi diem t_elapsed
typedef struct {
  robot_joint_state_t q_ref; // Vi tri / goc khop tham chieu (quy uoc tinh tay)
  robot_joint_state_t
      dq_ref; // Van toc khop tham chieu (deg/s, deg/s, mm/s, deg/s)
  robot_ik_target_t p_ref; // Toa do dau cong tac [x, y, z, phi] (mm, deg)
  robot_ik_target_t
      v_ref; // Van toc dau cong tac [vx, vy, vz (mm/s), vphi (deg/s)]
  bool valid;
} traj_point_t;

// Bo dieu phoi chu trinh Pick & Place 3 chang (Nang Z -> Di ngang -> Ha Z)
typedef struct {
  traj_config_t cfg;
  traj_plan_t stages[3]; // 0: Nang Z, 1: Di chuyen ngang, 2: Ha Z
  double stage_t0[3];    // Moc thoi gian bat dau tung chang (s)
  double total_duration; // Tong thoi gian ca chu trinh (s)
  bool valid;
} traj_pnp_t;

/**
 * @brief Khoi tao cau hinh mac dinh tu thong so hinh hoc robot.
 */
void traj_config_init(traj_config_t *cfg, const robot_ik_config_t *geom);

/**
 * @brief Pha 1: Lap ke hoach cho 1 chang P0 -> Pf trong thoi gian duration (s).
 *        Neu co q_current != NULL, uu tien chon nhanh khop trung voi q_current.
 */
esp_err_t traj_plan_p2p(const traj_config_t *cfg, const robot_ik_target_t *p0,
                        const robot_ik_target_t *pf,
                        const robot_joint_state_t *q_current, double duration,
                        traj_plan_t *plan);

/**
 * @brief Pha 2: Tinh trang thai khop va diem cuoi tai thoi diem t_elapsed (0 <=
 * t <= T). Tra ve ca van toc khop (dq_ref) va van toc dau cong tac (v_ref).
 */
esp_err_t traj_eval(const traj_config_t *cfg, const traj_plan_t *plan,
                    double t_elapsed, traj_point_t *out);

/**
 * @brief Lap ke hoach tron goi 3 chang Pick & Place:
 *        P_pick -> [P_pick.x, P_pick.y, z_safe] -> [P_place.x, P_place.y,
 * z_safe] -> P_place
 */
esp_err_t traj_pnp_plan(const traj_config_t *cfg,
                        const robot_ik_target_t *p_pick,
                        const robot_ik_target_t *p_place,
                        const robot_joint_state_t *q_current, double z_safe,
                        double t_z, double t_xy, traj_pnp_t *pnp);

/**
 * @brief Lay diem quy dao cua chu trinh Pick & Place tai thoi diem t_elapsed.
 */
esp_err_t traj_pnp_eval(const traj_pnp_t *pnp, double t_elapsed,
                        traj_point_t *out, bool *finished);

// ============================================================================
// TUONG THICH Trajectory_PointtoPoint.txt (MATLAB / Simulink)
//
//   [q_ref, P_ref, V_ref, success] =
//       Trajectory_PointtoPoint(t, P0, Pf, V0, Vf, t0, tf)
//
// Ban MATLAB giu "persistent" de chi lap ke hoach khi co lenh moi (P0, Pf, t0,
// tf doi). Ban C dung struct traj_p2p_state_t thay cho persistent.
// ============================================================================

typedef struct {
  bool has_plan;     // Da nhan it nhat 1 lenh
  bool cached_valid; // Ke hoach cua lenh hien tai hop le
  esp_err_t last_err;
  robot_ik_target_t last_P0;
  robot_ik_target_t last_Pf;
  double last_t0;
  double last_tf;
  traj_plan_t plan;
} traj_p2p_state_t;

/**
 * @brief Dua bo nho trang thai ve ban dau (tuong ung isempty(has_plan)).
 */
void traj_p2p_state_init(traj_p2p_state_t *st);

/**
 * @brief Tuong duong Trajectory_PointtoPoint(t, P0, Pf, V0, Vf, t0, tf).
 *
 * - T = tf - t0 <= 1e-6              -> ESP_ERR_INVALID_ARG
 * - Chi lap ke hoach khi lenh moi (so sanh sai so 1e-6 nhu ban MATLAB).
 * - Khong co nghiem IK / ngoai vung lam viec -> ma loi cua traj_plan_p2p
 *   (ban MATLAB: success = false). Loi duoc nho den khi co lenh moi.
 * - Khi loi: out->valid = false, q_ref = 0, v_ref = 0, p_ref = P0.
 * - V0, Vf: nhan de giu giao dien giong MATLAB nhung BI BO QUA (van toc dau
 *   va cuoi luon bang 0, dung nhu code MATLAB dang chay). Co the truyen NULL.
 * - q_hint (co the NULL): goc khop hien tai, uu tien chon nhanh khop lien tuc.
 *   MATLAB goc khong co tham so nay (= NULL).
 */
esp_err_t traj_p2p_step(const traj_config_t *cfg, traj_p2p_state_t *st,
                        double t, const robot_ik_target_t *P0,
                        const robot_ik_target_t *Pf,
                        const robot_ik_target_t *V0,
                        const robot_ik_target_t *Vf, double t0, double tf,
                        const robot_joint_state_t *q_hint, traj_point_t *out);

// ============================================================================
// TUONG THICH MultiPoint_Sequencer(t).txt (MATLAB / Simulink)
//
//   [P0, Pf, V0, Vf, t0, tf] = MultiPoint_Sequencer(t)
//
// Home + N diem. Moi cap diem lien tiep chia 3 chang:
//   0) Nang Z len z_safe tai (x, y, phi) hien tai        (t_z giay)
//   1) Di chuyen ngang sang (x, y, phi) tiep theo        (t_xy giay)
//   2) Ha Z xuong z cua diem tiep theo                  (t_z giay)
// Chu ky moi cap = t_z + t_xy + t_z. Het hanh trinh thi giu nguyen diem cuoi.
// ============================================================================

// Mo ta chang dang chay tai thoi diem t (= dau ra cua MultiPoint_Sequencer)
typedef struct {
  robot_ik_target_t P0; // Diem dau cua chang
  robot_ik_target_t Pf; // Diem cuoi cua chang
  robot_ik_target_t V0; // Luon = 0
  robot_ik_target_t Vf; // Luon = 0
  double t0;            // Thoi diem bat dau chang (s, tinh tu luc bat dau)
  double tf;            // Thoi diem ket thuc chang (s)
  int segment;          // Cap diem thu may, tu 0 den N-1 (N = so diem - 1)
  int stage;            // 0: Nang Z, 1: Di ngang, 2: Ha Z
  int plan_index;       // Chi so trong traj_seq_t.stages = 3*segment + stage
  bool holding;         // true khi t >= total_T (giu diem cuoi)
} traj_stage_t;

typedef struct {
  traj_config_t cfg;
  robot_ik_target_t points[TRAJ_SEQ_MAX_POINTS]; // [0] = Home
  int num_pts;                                   // Tinh ca Home
  double z_safe;                                 // Cao do nang an toan (mm)
  double t_z;                                    // Thoi gian len/xuong Z (s)
  double t_xy;                                   // Thoi gian di ngang (s)
  double cycle_T;                                // t_z + t_xy + t_z
  double total_T;                                // (num_pts - 1) * cycle_T
  traj_plan_t stages[TRAJ_SEQ_MAX_STAGES];       // Ket qua traj_seq_plan
  bool planned;
  int fail_index; // Chang bi loi khi lap ke hoach (-1 neu khong co)
} traj_seq_t;

/**
 * @brief Khoi tao bo dieu phoi voi diem Home (diem 0) va thong so thoi gian.
 *        Struct kha lon (vai KB): khai bao static/global, khong dat tren stack.
 */
esp_err_t traj_seq_init(traj_seq_t *seq, const traj_config_t *cfg,
                        const robot_ik_target_t *home, double z_safe,
                        double t_z, double t_xy);

/**
 * @brief Them 1 diem muc tieu vao cuoi danh sach (ESP_ERR_NO_MEM neu day).
 *        Huy ke hoach da lap (phai goi lai traj_seq_plan).
 */
esp_err_t traj_seq_add_point(traj_seq_t *seq, const robot_ik_target_t *p);

/**
 * @brief Tuong duong MultiPoint_Sequencer(t): xac dinh chang dang chay tai t.
 *        Khong can lap ke hoach truoc, chi dung danh sach diem. Can >= 2 diem.
 */
esp_err_t traj_seq_stage_at(const traj_seq_t *seq, double t,
                            traj_stage_t *out);

/**
 * @brief Lap ke hoach TOAN BO cac chang (Trajectory_PointtoPoint cho tung chang)
 *        mot lan truoc khi chay. Nghiem IK duoc noi tiep: nhanh cuoi cua chang
 *        k la nhanh dau cua chang k+1 (khong nhay khop giua cac chang).
 *        q_current (co the NULL) uu tien nhanh cho chang dau tien.
 *        Neu loi, seq->fail_index la chang bi loi.
 */
esp_err_t traj_seq_plan(traj_seq_t *seq, const robot_joint_state_t *q_current);

/**
 * @brief Noi suy tai thoi diem t (giay, tinh tu luc bat dau chuoi).
 *        finished != NULL: true khi t >= total_T (robot giu tai diem cuoi).
 */
esp_err_t traj_seq_eval(const traj_seq_t *seq, double t, traj_point_t *out,
                        bool *finished);

#ifdef __cplusplus
}
#endif

#endif // TRAJ_H
