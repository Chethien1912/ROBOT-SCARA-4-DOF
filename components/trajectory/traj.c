/* ============================================================================
 * traj.c - QUY HOACH QUY DAO CARTESIAN BAC 5 (xem traj.h)
 *
 *   [1] Da thuc bac 5, doan thang
 *   [2] Quy doi khop / truc / pulse
 *   [3] IK lien tuc theo nhanh
 *   [4] Tham chieu khop (vi tri + van toc)
 *   [5] Kiem tra truoc khi chay
 * ============================================================================
 */

#include "traj.h"

#include <math.h>
#include <string.h>

#define TRAJ_PI 3.14159265358979323846
#define TRAJ_DEG2RAD(x) ((x) * TRAJ_PI / 180.0)

// Buoc h (theo s, khong thu nguyen) cua sai phan trung tam d(khop)/ds
#define TRAJ_DS_H 1e-3

/* ============================================================================
 * [1] DA THUC BAC 5, DOAN THANG
 * ============================================================================
 */

static bool pose_finite(const traj_pose_t *p) {
  return isfinite(p->x) && isfinite(p->y) && isfinite(p->z) &&
         isfinite(p->phi);
}

void traj_quintic(double u, double T, double *s, double *sd, double *sdd) {
  if (u <= 0.0) {
    *s = 0.0;
    *sd = 0.0;
    *sdd = 0.0;
    return;
  }

  if (u >= 1.0) {
    *s = 1.0;
    *sd = 0.0;
    *sdd = 0.0;
    return;
  }

  double u2 = u * u;
  double u3 = u2 * u;
  double u4 = u3 * u;
  double u5 = u4 * u;

  *s = 10.0 * u3 - 15.0 * u4 + 6.0 * u5;
  *sd = (30.0 * u2 - 60.0 * u3 + 30.0 * u4) / T;
  *sdd = (60.0 * u - 180.0 * u2 + 120.0 * u3) / (T * T);
}

esp_err_t traj_segment_init(traj_segment_t *seg, const traj_pose_t *pa,
                            const traj_pose_t *pb, double T) {
  if (seg == NULL || pa == NULL || pb == NULL) {
    return ESP_ERR_INVALID_ARG;
  }

  if (!pose_finite(pa) || !pose_finite(pb) || !isfinite(T) || T <= 0.0 ||
      T > TRAJ_T_MAX_S) {
    return ESP_ERR_INVALID_ARG;
  }

  memset(seg, 0, sizeof(*seg));
  seg->pa = *pa;
  seg->pb = *pb;
  seg->T = T;
  seg->kind = TRAJ_SEG_CARTESIAN;
  return ESP_OK;
}

void traj_segment_point(const traj_segment_t *seg, double s, traj_pose_t *p) {
  p->x = seg->pa.x + s * (seg->pb.x - seg->pa.x);
  p->y = seg->pa.y + s * (seg->pb.y - seg->pa.y);
  p->z = seg->pa.z + s * (seg->pb.z - seg->pa.z);
  p->phi = seg->pa.phi + s * (seg->pb.phi - seg->pa.phi);
}

void traj_segment_eval(const traj_segment_t *seg, double t, traj_ref_t *ref) {
  double dx = seg->pb.x - seg->pa.x;
  double dy = seg->pb.y - seg->pa.y;
  double dz = seg->pb.z - seg->pa.z;
  double dp = seg->pb.phi - seg->pa.phi;

  // Truoc / sau doan: traj_quintic tra s = 0 / 1 va sd = sdd = 0
  traj_quintic(t / seg->T, seg->T, &ref->s, &ref->sd, &ref->sdd);

  traj_segment_point(seg, ref->s, &ref->p);

  ref->v.x = ref->sd * dx;
  ref->v.y = ref->sd * dy;
  ref->v.z = ref->sd * dz;
  ref->v.phi = ref->sd * dp;

  ref->a.x = ref->sdd * dx;
  ref->a.y = ref->sdd * dy;
  ref->a.z = ref->sdd * dz;
  ref->a.phi = ref->sdd * dp;
}

/* ============================================================================
 * [2] QUY DOI KHOP / TRUC / PULSE
 * ============================================================================
 */

void traj_hand_to_drive(const traj_robot_t *r, const robot_joint_state_t *hand,
                        double drive[TRAJ_AXES]) {
  double s1 = r->sign[0] * hand->q1;
  double s2 = r->sign[1] * hand->q2;

  drive[0] = s1;
  drive[1] = s1 + s2; // servo 2 phu thuoc link 1
  drive[2] = r->sign[2] * hand->q3;
  drive[3] = r->sign[3] * hand->q4;
}

void traj_drive_to_hand(const traj_robot_t *r, const double drive[TRAJ_AXES],
                        robot_joint_state_t *hand) {
  double s1 = drive[0];
  double s2 = drive[1] - drive[0];

  hand->q1 = s1 / r->sign[0];
  hand->q2 = s2 / r->sign[1];
  hand->q3 = drive[2] / r->sign[2];
  hand->q4 = drive[3] / r->sign[3];
}

double traj_drive_to_pulse(const traj_robot_t *r, int axis, double drive) {
  double motor_deg;

  if (axis == 2) {
    // mm -> vong vitme -> vong dong co -> do
    motor_deg = (drive / r->q3_mm_per_rev) * r->gear[axis] * 360.0;
  } else {
    motor_deg = drive * r->gear[axis];
  }

  return motor_deg * r->pulse_per_rev / 360.0;
}

double traj_pulse_to_drive(const traj_robot_t *r, int axis, double pulse) {
  double motor_deg = pulse * 360.0 / r->pulse_per_rev;

  if (axis == 2) {
    return (motor_deg / 360.0 / r->gear[axis]) * r->q3_mm_per_rev;
  }

  return motor_deg / r->gear[axis];
}

esp_err_t traj_pose_from_joint(const traj_robot_t *r,
                               const robot_joint_state_t *hand,
                               traj_pose_t *p);

esp_err_t traj_segment_init_joint(traj_segment_t *seg, const traj_robot_t *r,
                                  const robot_joint_state_t *qa,
                                  const robot_joint_state_t *qb, double T) {
  if (seg == NULL || r == NULL || qa == NULL || qb == NULL) {
    return ESP_ERR_INVALID_ARG;
  }

  if (!isfinite(qa->q1) || !isfinite(qa->q2) || !isfinite(qa->q3) ||
      !isfinite(qa->q4) || !isfinite(qb->q1) || !isfinite(qb->q2) ||
      !isfinite(qb->q3) || !isfinite(qb->q4) || !isfinite(T) || T <= 0.0 ||
      T > TRAJ_T_MAX_S) {
    return ESP_ERR_INVALID_ARG;
  }

  traj_pose_t pa, pb;

  if (traj_pose_from_joint(r, qa, &pa) != ESP_OK ||
      traj_pose_from_joint(r, qb, &pb) != ESP_OK) {
    return ESP_FAIL;
  }

  memset(seg, 0, sizeof(*seg));
  seg->pa = pa;
  seg->pb = pb;
  seg->T = T;
  seg->kind = TRAJ_SEG_JOINT;
  seg->qa = *qa;
  seg->qb = *qb;
  return ESP_OK;
}

esp_err_t traj_pose_from_joint(const traj_robot_t *r,
                               const robot_joint_state_t *hand,
                               traj_pose_t *p) {
  robot_fk_config_t cfg = {
      .l0 = r->ik.l0,
      .l1 = r->ik.l1,
      .l2 = r->ik.l2,
      .l3 = r->ik.l3,
      .k = r->ik.k,
  };
  robot_fk_result_t res;

  esp_err_t err = robot_fk_calculate(&cfg, hand, &res);

  if (err != ESP_OK) {
    return err;
  }

  p->x = res.position.x;
  p->y = res.position.y;
  p->z = res.position.z;
  p->phi = hand->q1 + hand->q2 + hand->q4; // q4 = phi - q1 - q2 (robot_ik.c)
  return ESP_OK;
}

/* ============================================================================
 * [3] IK LIEN TUC THEO NHANH
 * ============================================================================
 */

static bool in_range(double v, double lo, double hi) {
  return v >= lo && v <= hi;
}

static bool joints_in_limits(const robot_joint_state_t *q) {
  return in_range(q->q1, Q1_MIN, Q1_MAX) && in_range(q->q2, Q2_MIN, Q2_MAX) &&
         in_range(q->q3, Q3_MIN, Q3_MAX) && in_range(q->q4, Q4_MIN, Q4_MAX);
}

// Cuon goc ve trong +-180 do quanh ref (tranh nhay 360 do cua atan2)
static double unwrap_near(double a, double ref) {
  while (a - ref > 180.0) {
    a -= 360.0;
  }

  while (a - ref < -180.0) {
    a += 360.0;
  }

  return a;
}

static double joint_distance(const robot_joint_state_t *a,
                             const robot_joint_state_t *b) {
  return fabs(a->q1 - b->q1) + fabs(a->q2 - b->q2) + fabs(a->q3 - b->q3) +
         fabs(a->q4 - b->q4);
}

static int branch_of(const robot_joint_state_t *q) { return q->q2 >= 0.0 ? 1 : -1; }

esp_err_t traj_ik_follow(const robot_ik_config_t *ik, const traj_pose_t *pose,
                         const robot_joint_state_t *prev, int *branch,
                         robot_joint_state_t *q) {
  if (ik == NULL || pose == NULL || branch == NULL || q == NULL) {
    return ESP_ERR_INVALID_ARG;
  }

  robot_ik_target_t target = {
      .x = pose->x, .y = pose->y, .z = pose->z, .phi = pose->phi};
  robot_ik_result_t res;

  esp_err_t err = robot_ik_calculate(ik, &target, &res);

  if (err != ESP_OK) {
    return err; // thuong la ESP_ERR_NOT_FOUND
  }

  int pick = -1;
  double best = 0.0;

  for (int i = 0; i < res.solution_count; i++) {
    robot_joint_state_t c = res.solution[i];

    // Cuon ve gan prev truoc, roi kiem tra lai gioi han
    if (prev != NULL) {
      c.q1 = unwrap_near(c.q1, prev->q1);
      c.q2 = unwrap_near(c.q2, prev->q2);
      c.q4 = unwrap_near(c.q4, prev->q4);

      if (!joints_in_limits(&c)) {
        continue;
      }
    }

    if (*branch != 0) {
      if (branch_of(&c) != *branch) {
        continue;
      }

      pick = i;
      res.solution[i] = c;
      break;
    }

    double d = (prev != NULL) ? joint_distance(&c, prev) : 0.0;

    if (pick < 0 || d < best) {
      pick = i;
      best = d;
      res.solution[i] = c;
    }
  }

  if (pick < 0) {
    // Co nghiem nhung khong cai nao thuoc nhanh dang giu / trong gioi han
    return (*branch != 0) ? ESP_ERR_INVALID_STATE : ESP_ERR_NOT_FOUND;
  }

  *q = res.solution[pick];
  *branch = branch_of(q);
  return ESP_OK;
}

/* ============================================================================
 * [4] THAM CHIEU KHOP (VI TRI + VAN TOC)
 * ============================================================================
 */

static esp_err_t pose_to_pulses(const traj_robot_t *r, const traj_pose_t *p,
                                const robot_joint_state_t *prev, int *branch,
                                robot_joint_state_t *q, double pulse[TRAJ_AXES]) {
  esp_err_t err = traj_ik_follow(&r->ik, p, prev, branch, q);

  if (err != ESP_OK) {
    return err;
  }

  double drive[TRAJ_AXES];

  traj_hand_to_drive(r, q, drive);

  for (int a = 0; a < TRAJ_AXES; a++) {
    pulse[a] = traj_drive_to_pulse(r, a, drive[a]);
  }

  return ESP_OK;
}

esp_err_t traj_joint_ref(const traj_robot_t *r, const traj_segment_t *seg,
                         double t, const robot_joint_state_t *prev,
                         int *branch, traj_joint_ref_t *out) {
  if (r == NULL || seg == NULL || branch == NULL || out == NULL) {
    return ESP_ERR_INVALID_ARG;
  }

  traj_ref_t ref;

  traj_segment_eval(seg, t, &ref);

  if (seg->kind == TRAJ_SEG_JOINT) {
    // Noi suy truc tiep trong khong gian khop: pulse tuyen tinh theo s
    double da[TRAJ_AXES], db[TRAJ_AXES];

    out->q.q1 = seg->qa.q1 + ref.s * (seg->qb.q1 - seg->qa.q1);
    out->q.q2 = seg->qa.q2 + ref.s * (seg->qb.q2 - seg->qa.q2);
    out->q.q3 = seg->qa.q3 + ref.s * (seg->qb.q3 - seg->qa.q3);
    out->q.q4 = seg->qa.q4 + ref.s * (seg->qb.q4 - seg->qa.q4);
    out->sin_q2 = sin(TRAJ_DEG2RAD(out->q.q2));

    double dq[TRAJ_AXES];

    traj_hand_to_drive(r, &out->q, dq);
    traj_hand_to_drive(r, &seg->qa, da);
    traj_hand_to_drive(r, &seg->qb, db);

    for (int a = 0; a < TRAJ_AXES; a++) {
      out->pulse[a] = traj_drive_to_pulse(r, a, dq[a]);
      out->pps[a] = (traj_drive_to_pulse(r, a, db[a]) -
                     traj_drive_to_pulse(r, a, da[a])) *
                    ref.sd;
    }

    if (branch != NULL) {
      *branch = (out->q.q2 >= 0.0) ? 1 : -1;
    }

    return ESP_OK;
  }

  esp_err_t err = pose_to_pulses(r, &ref.p, prev, branch, &out->q, out->pulse);

  if (err != ESP_OK) {
    return err;
  }

  out->sin_q2 = sin(TRAJ_DEG2RAD(out->q.q2));

  for (int a = 0; a < TRAJ_AXES; a++) {
    out->pps[a] = 0.0;
  }

  if (ref.sd == 0.0) {
    return ESP_OK; // dau / cuoi doan: van toc tham chieu = 0
  }

  // d(pulse)/ds bang sai phan trung tam cua IK theo s, cung nhanh
  double sa = ref.s - TRAJ_DS_H;
  double sb = ref.s + TRAJ_DS_H;

  if (sa < 0.0) {
    sa = 0.0;
  }

  if (sb > 1.0) {
    sb = 1.0;
  }

  traj_pose_t pa, pb;
  robot_joint_state_t qa, qb;
  double pul_a[TRAJ_AXES], pul_b[TRAJ_AXES];
  int br = *branch;

  traj_segment_point(seg, sa, &pa);
  traj_segment_point(seg, sb, &pb);

  err = pose_to_pulses(r, &pa, &out->q, &br, &qa, pul_a);

  if (err != ESP_OK) {
    return err;
  }

  err = pose_to_pulses(r, &pb, &out->q, &br, &qb, pul_b);

  if (err != ESP_OK) {
    return err;
  }

  for (int a = 0; a < TRAJ_AXES; a++) {
    out->pps[a] = (pul_b[a] - pul_a[a]) / (sb - sa) * ref.sd;
  }

  return ESP_OK;
}

/* ============================================================================
 * [5] KIEM TRA TRUOC KHI CHAY
 * ============================================================================
 */

const char *traj_reason_str(traj_reason_t reason) {
  switch (reason) {
  case TRAJ_OK:
    return "hop le";
  case TRAJ_ERR_INPUT:
    return "du lieu hoac cau hinh khong hop le";
  case TRAJ_ERR_START_IK:
    return "diem dau ngoai tam voi hoac vuot gioi han khop";
  case TRAJ_ERR_PATH_IK:
    return "duong thang di qua diem ngoai tam voi hoac vuot gioi han khop";
  case TRAJ_ERR_BRANCH:
    return "nhanh nghiem IK bi mat giua duong (can doi nhanh)";
  case TRAJ_ERR_JUMP:
    return "khop nhay bat thuong giua 2 mau (gan ky di)";
  case TRAJ_ERR_SINGULAR:
    return "duong di qua vung gan ky di (q2 gan 0)";
  case TRAJ_ERR_PULSE_RANGE:
    return "vuot gioi han pulse cua driver";
  case TRAJ_ERR_SPEED:
    return "toc do truc vuot Axis Max Speed (tang thoi gian T)";
  case TRAJ_ERR_ACCEL:
    return "gia toc truc vuot kha nang tang toc cua driver (tang thoi gian T)";
  case TRAJ_ERR_REVERSALS:
    return "truc dao chieu qua nhieu lan tren duong thang nay";
  default:
    return "loi khac";
  }
}

static esp_err_t reject(traj_check_t *out, traj_reason_t reason, double u,
                        int axis) {
  out->reason = reason;
  out->fail_u = u;
  out->fail_axis = axis;
  return ESP_FAIL;
}

static int sample_count(const traj_segment_t *seg) {
  double dx = seg->pb.x - seg->pa.x;
  double dy = seg->pb.y - seg->pa.y;
  double dz = seg->pb.z - seg->pa.z;
  double L = sqrt(dx * dx + dy * dy + dz * dz);
  double dphi = fabs(seg->pb.phi - seg->pa.phi);

  // Toc do dinh cua da thuc bac 5 = 1.875 * quang duong / T
  double n = TRAJ_CHECK_MIN_SAMPLES;
  double by_time = seg->T / TRAJ_CHECK_DT_S;
  double by_len = 1.875 * L / TRAJ_CHECK_STEP_MM;
  double by_phi = 1.875 * dphi / TRAJ_CHECK_STEP_DEG;

  if (by_time > n) {
    n = by_time;
  }

  if (by_len > n) {
    n = by_len;
  }

  if (by_phi > n) {
    n = by_phi;
  }

  if (n > TRAJ_CHECK_MAX_SAMPLES) {
    n = TRAJ_CHECK_MAX_SAMPLES;
  }

  return (int)ceil(n);
}

esp_err_t traj_check_segment(const traj_robot_t *r, const traj_limits_t *lim,
                             const traj_segment_t *seg,
                             const robot_joint_state_t *q_start,
                             traj_check_t *out) {
  if (out == NULL) {
    return ESP_ERR_INVALID_ARG;
  }

  memset(out, 0, sizeof(*out));
  out->fail_axis = -1;
  out->min_abs_sin_q2 = 1e9;

  if (r == NULL || lim == NULL || seg == NULL || !isfinite(seg->T) ||
      seg->T <= 0.0 || !pose_finite(&seg->pa) || !pose_finite(&seg->pb) ||
      !(r->pulse_per_rev > 0.0) || !(r->q3_mm_per_rev > 0.0) ||
      !(lim->max_pulse > 0.0)) {
    return reject(out, TRAJ_ERR_INPUT, 0.0, -1);
  }

  for (int a = 0; a < TRAJ_AXES; a++) {
    if (!(lim->max_pps[a] > 0.0) || !(lim->acc_pps2[a] > 0.0) ||
        !(r->gear[a] > 0.0) || !(fabs(r->sign[a]) == 1.0)) {
      return reject(out, TRAJ_ERR_INPUT, 0.0, a);
    }
  }

  int N = sample_count(seg);
  double dt = seg->T / N;

  out->n_samples = N + 1;

  robot_joint_state_t prev_q = {0};
  bool have_prev = false;
  int branch = 0;
  traj_pose_t prev_p = seg->pa;
  double pps_prev[TRAJ_AXES] = {0};

  // Trang thai tim cuc tri (dao chieu) cua tung truc
  int dir[TRAJ_AXES] = {0};
  double cand[TRAJ_AXES] = {0};
  double cand_t[TRAJ_AXES] = {0};
  double pmin[TRAJ_AXES], pmax[TRAJ_AXES];
  bool overflow[TRAJ_AXES] = {false};
  bool in_exit_zone = true; // doan JOINT: duoc phep ky di CHI o dau doan
  bool last_singular = false;

  for (int i = 0; i <= N; i++) {
    double t = i * dt;
    double u = (double)i / N;
    traj_joint_ref_t ref;
    traj_ref_t pr;

    const robot_joint_state_t *seed = have_prev ? &prev_q : q_start;

    esp_err_t err = traj_joint_ref(r, seg, t, seed, &branch, &ref);

    if (err != ESP_OK) {
      if (err == ESP_ERR_INVALID_STATE) {
        return reject(out, TRAJ_ERR_BRANCH, u, -1);
      }

      if (err == ESP_ERR_NOT_FOUND) {
        return reject(out, (i == 0) ? TRAJ_ERR_START_IK : TRAJ_ERR_PATH_IK, u,
                      -1);
      }

      return reject(out, TRAJ_ERR_INPUT, u, -1);
    }

    traj_segment_eval(seg, t, &pr);

    if (seg->kind == TRAJ_SEG_JOINT &&
        traj_pose_from_joint(r, &ref.q, &pr.p) != ESP_OK) {
      return reject(out, TRAJ_ERR_INPUT, u, -1);
    }

    // --- Gan ky di ---
    double asin_q2 = fabs(ref.sin_q2);

    if (asin_q2 < out->min_abs_sin_q2) {
      out->min_abs_sin_q2 = asin_q2;
    }

    last_singular = asin_q2 < TRAJ_MIN_SIN_Q2;

    if (last_singular) {
      /*
       * Cartesian: khong bao gio duoc ky di. Khop (thoat ky di): chi duoc o
       * DAU doan; roi da vao vung an toan thi khong duoc quay lai.
       */
      if (seg->kind != TRAJ_SEG_JOINT || !in_exit_zone) {
        return reject(out, TRAJ_ERR_SINGULAR, u, -1);
      }
    } else {
      in_exit_zone = false;
    }

    // --- Lien tuc nghiem + buoc Cartesian ---
    if (i > 0) {
      if (fabs(ref.q.q1 - prev_q.q1) > TRAJ_MAX_JUMP ||
          fabs(ref.q.q2 - prev_q.q2) > TRAJ_MAX_JUMP ||
          fabs(ref.q.q3 - prev_q.q3) > TRAJ_MAX_JUMP ||
          fabs(ref.q.q4 - prev_q.q4) > TRAJ_MAX_JUMP) {
        return reject(out, TRAJ_ERR_JUMP, u, -1);
      }

      double dx = pr.p.x - prev_p.x;
      double dy = pr.p.y - prev_p.y;
      double dz = pr.p.z - prev_p.z;
      double step = sqrt(dx * dx + dy * dy + dz * dz);

      if (step > out->max_cart_step_mm) {
        out->max_cart_step_mm = step;
      }
    }

    // --- Pulse, toc do, gia toc, cuc tri tung truc ---
    for (int a = 0; a < TRAJ_AXES; a++) {
      double x = ref.pulse[a];

      if (fabs(x) > lim->max_pulse) {
        return reject(out, TRAJ_ERR_PULSE_RANGE, u, a);
      }

      double v = fabs(ref.pps[a]);

      if (v > lim->max_pps[a]) {
        return reject(out, TRAJ_ERR_SPEED, u, a);
      }

      if (v > out->peak_pps[a]) {
        out->peak_pps[a] = v;
      }

      if (i > 0) {
        double acc = fabs(ref.pps[a] - pps_prev[a]) / dt;

        if (acc > lim->acc_pps2[a]) {
          return reject(out, TRAJ_ERR_ACCEL, u, a);
        }

        if (acc > out->peak_acc[a]) {
          out->peak_acc[a] = acc;
        }
      }

      pps_prev[a] = ref.pps[a];

      if (i == 0) {
        out->pulse_start[a] = x;
        pmin[a] = x;
        pmax[a] = x;
      } else {
        if (x < pmin[a]) {
          pmin[a] = x;
        }

        if (x > pmax[a]) {
          pmax[a] = x;
        }

        if (dir[a] == 0) {
          if (fabs(x - out->pulse_start[a]) >= TRAJ_REVERSAL_HYST_PULSE) {
            dir[a] = (x > out->pulse_start[a]) ? 1 : -1;
            cand[a] = x;
            cand_t[a] = t;
          }
        } else if (dir[a] * (x - cand[a]) > 0.0) {
          cand[a] = x;
          cand_t[a] = t;
        } else if (dir[a] * (cand[a] - x) >= TRAJ_REVERSAL_HYST_PULSE) {
          // Dao chieu: cand la cuc tri cua chang hien tai
          if (out->stages[a] >= TRAJ_MAX_STAGES - 1) {
            overflow[a] = true;
          } else {
            out->stage_end_pulse[a][out->stages[a]] = cand[a];
            out->stage_end_t[a][out->stages[a]] = cand_t[a];
            out->stages[a]++;
          }

          dir[a] = -dir[a];
          cand[a] = x;
          cand_t[a] = t;
        }
      }

      if (i == N) {
        out->pulse_end[a] = x;
      }
    }

    if (i == 0) {
      out->q_start = ref.q;
      out->branch = branch;
    }

    if (i == N) {
      out->q_end = ref.q;
    }

    prev_q = ref.q;
    prev_p = pr.p;
    have_prev = true;
  }

  // Doan khop phai KET THUC o cau hinh khong ky di (neu khong chi la dung yen)
  if (seg->kind == TRAJ_SEG_JOINT && last_singular) {
    return reject(out, TRAJ_ERR_SINGULAR, 1.0, -1);
  }

  // --- Tong ket tung truc ---
  for (int a = 0; a < TRAJ_AXES; a++) {
    out->moves[a] = (pmax[a] - pmin[a]) >= 1.0;
    out->slow[a] = out->moves[a] && out->peak_pps[a] < TRAJ_SLOW_AXIS_PPS;

    if (!out->moves[a] || out->slow[a]) {
      // Khong chay, hoac chay 1 lan toc do trung binh (bo qua dao chieu nho)
      out->stages[a] = 1;
      out->stage_end_pulse[a][0] = out->pulse_end[a];
      out->stage_end_t[a][0] = seg->T;
      continue;
    }

    if (overflow[a]) {
      return reject(out, TRAJ_ERR_REVERSALS, 1.0, a);
    }

    out->stage_end_pulse[a][out->stages[a]] = out->pulse_end[a];
    out->stage_end_t[a][out->stages[a]] = seg->T;
    out->stages[a]++;
  }

  out->reason = TRAJ_OK;
  return ESP_OK;
}
