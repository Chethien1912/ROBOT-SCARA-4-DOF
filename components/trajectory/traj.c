#include "traj.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define TRAJ_PI 3.14159265358979323846
#define TRAJ_EPS 1e-6
#define TRAJ_DEADZONE_PAD 2.0 // Bien an toan cong them vao r_min (mm)
#define TRAJ_CHECK_STEPS 30   // So diem quet kiem tra va cham tru tam

static inline double deg_to_rad(double deg) { return deg * TRAJ_PI / 180.0; }

static inline double clamp_val(double v, double lo, double hi) {
  if (v < lo)
    return lo;
  if (v > hi)
    return hi;
  return v;
}

// Kiem tra diem P co nam trong vanh khan XY [r_min, r_max] khong
static bool check_workspace_xy(const traj_config_t *cfg,
                               const robot_ik_target_t *p) {
  double r2 = p->x * p->x + p->y * p->y;
  double r_lo = cfg->r_min - TRAJ_EPS;
  double r_hi = cfg->r_max + TRAJ_EPS;
  if (r_lo < 0.0)
    r_lo = 0.0;
  return (r2 >= r_lo * r_lo) && (r2 <= r_hi * r_hi);
}

// Tinh binh phuong ban kinh XY tu goc khop q1, q2 (deg)
static double forward_radius_sq(const traj_config_t *cfg, double q1_deg,
                                double q2_deg) {
  double q1 = deg_to_rad(q1_deg);
  double q2 = deg_to_rad(q2_deg);
  double x = cfg->geom.l1 * cos(q1) + cfg->geom.l2 * cos(q1 + q2);
  double y = cfg->geom.l1 * sin(q1) + cfg->geom.l2 * sin(q1 + q2);
  return x * x + y * y;
}

// Noi suy da thuc Hermite bac 3 cho 1 truc
static void cubic_hermite_1d(double p0, double pf, double v0, double vf,
                             double u, double T, double *p_out, double *v_out) {
  double u2 = u * u;
  double u3 = u2 * u;

  double h00 = 2.0 * u3 - 3.0 * u2 + 1.0;
  double h10 = u3 - 2.0 * u2 + u;
  double h01 = -2.0 * u3 + 3.0 * u2;
  double h11 = u3 - u2;

  double dh00 = 6.0 * u2 - 6.0 * u;
  double dh10 = 3.0 * u2 - 4.0 * u + 1.0;
  double dh01 = -6.0 * u2 + 6.0 * u;
  double dh11 = 3.0 * u2 - 2.0 * u;

  *p_out = h00 * p0 + h10 * T * v0 + h01 * pf + h11 * T * vf;
  *v_out = (dh00 * p0 + dh10 * T * v0 + dh01 * pf + dh11 * T * vf) / T;
}

static void cubic_hermite_joint(const robot_joint_state_t *q0,
                                const robot_joint_state_t *qf,
                                const robot_joint_state_t *dq0,
                                const robot_joint_state_t *dqf, double u,
                                double T, robot_joint_state_t *q_out,
                                robot_joint_state_t *dq_out) {
  cubic_hermite_1d(q0->q1, qf->q1, dq0->q1, dqf->q1, u, T, &q_out->q1,
                   &dq_out->q1);
  cubic_hermite_1d(q0->q2, qf->q2, dq0->q2, dqf->q2, u, T, &q_out->q2,
                   &dq_out->q2);
  cubic_hermite_1d(q0->q3, qf->q3, dq0->q3, dqf->q3, u, T, &q_out->q3,
                   &dq_out->q3);
  cubic_hermite_1d(q0->q4, qf->q4, dq0->q4, dqf->q4, u, T, &q_out->q4,
                   &dq_out->q4);
}

static double joint_cost(const robot_joint_state_t *a,
                         const robot_joint_state_t *b) {
  return fabs(b->q1 - a->q1) + fabs(b->q2 - a->q2) + 0.2 * fabs(b->q4 - a->q4);
}

// ============================================================================
// PUBLIC API
// ============================================================================

void traj_config_init(traj_config_t *cfg, const robot_ik_config_t *geom) {
  if (cfg == NULL || geom == NULL)
    return;
  cfg->geom = *geom;
  cfg->r_min = TRAJ_DEFAULT_R_MIN_MM;
  cfg->r_max = TRAJ_DEFAULT_R_MAX_MM;
}

esp_err_t traj_plan_p2p(const traj_config_t *cfg, const robot_ik_target_t *p0,
                        const robot_ik_target_t *pf,
                        const robot_joint_state_t *q_current, double duration,
                        traj_plan_t *plan) {
  if (cfg == NULL || p0 == NULL || pf == NULL || plan == NULL) {
    return ESP_ERR_INVALID_ARG;
  }

  memset(plan, 0, sizeof(*plan));

  if (!isfinite(duration) || duration <= TRAJ_EPS) {
    return ESP_ERR_INVALID_ARG;
  }

  if (!check_workspace_xy(cfg, p0) || !check_workspace_xy(cfg, pf)) {
    return ESP_ERR_NOT_FOUND;
  }

  // 1. Giai IK tai P0 va Pf bang component inverse_kinematic cua ban
  robot_ik_result_t ik0, ikf;
  esp_err_t err = robot_ik_calculate(&cfg->geom, p0, &ik0);
  if (err != ESP_OK || ik0.solution_count == 0) {
    return (err == ESP_OK) ? ESP_ERR_NOT_FOUND : err;
  }

  err = robot_ik_calculate(&cfg->geom, pf, &ikf);
  if (err != ESP_OK || ikf.solution_count == 0) {
    return (err == ESP_OK) ? ESP_ERR_NOT_FOUND : err;
  }

  // 2. Chon cap nghiem (q_start, q_end) toi uu
  double best_cost = INFINITY;
  for (int i = 0; i < ik0.solution_count; ++i) {
    // Neu biet goc khop hien tai, phat nang neu q_start lech khoi q_current
    double start_penalty = 0.0;
    if (q_current != NULL) {
      start_penalty = 10.0 * joint_cost(q_current, &ik0.solution[i]);
    }

    for (int j = 0; j < ikf.solution_count; ++j) {
      double cost =
          start_penalty + joint_cost(&ik0.solution[i], &ikf.solution[j]);
      if (cost < best_cost) {
        best_cost = cost;
        plan->q_start = ik0.solution[i];
        plan->q_end = ikf.solution[j];
      }
    }
  }

  // 3. Quet kiem tra quy dao khop co cham vung chet o tam (r < r_min + 2mm)
  // khong
  double limit_r = cfg->r_min + TRAJ_DEADZONE_PAD;
  double limit_r2 = limit_r * limit_r;
  bool hit_deadzone = false;

  for (int step = 1; step < TRAJ_CHECK_STEPS; ++step) {
    double s = (double)step / (double)TRAJ_CHECK_STEPS;
    double q1_t = (1.0 - s) * plan->q_start.q1 + s * plan->q_end.q1;
    double q2_t = (1.0 - s) * plan->q_start.q2 + s * plan->q_end.q2;

    if (forward_radius_sq(cfg, q1_t, q2_t) < limit_r2) {
      hit_deadzone = true;
      break;
    }
  }

  // 4. Neu cat qua tru tam -> chen diem trung gian duoi tay q2_mid = 0 deg
  if (hit_deadzone) {
    plan->q_mid.q1 = 0.5 * (plan->q_start.q1 + plan->q_end.q1);
    plan->q_mid.q2 = 0.0;
    plan->q_mid.q3 = 0.5 * (plan->q_start.q3 + plan->q_end.q3);
    plan->q_mid.q4 = 0.5 * (plan->q_start.q4 + plan->q_end.q4);
    plan->use_mid = true;
  }

  plan->duration = duration;
  plan->valid = true;
  return ESP_OK;
}

esp_err_t traj_eval(const traj_config_t *cfg, const traj_plan_t *plan,
                    double t_elapsed, traj_point_t *out) {
  if (cfg == NULL || plan == NULL || out == NULL) {
    return ESP_ERR_INVALID_ARG;
  }
  if (!plan->valid || plan->duration <= TRAJ_EPS) {
    out->valid = false;
    return ESP_ERR_INVALID_STATE;
  }
  if (!isfinite(t_elapsed)) {
    out->valid = false;
    return ESP_ERR_INVALID_ARG;
  }

  double tau = clamp_val(t_elapsed / plan->duration, 0.0, 1.0);
  robot_joint_state_t zero_v = {0.0, 0.0, 0.0, 0.0};

  if (!plan->use_mid) {
    cubic_hermite_joint(&plan->q_start, &plan->q_end, &zero_v, &zero_v, tau,
                        plan->duration, &out->q_ref, &out->dq_ref);
  } else {
    double t_seg = 0.5 * plan->duration;
    robot_joint_state_t v_mid = {
        .q1 = 0.5 * (plan->q_end.q1 - plan->q_start.q1) / t_seg,
        .q2 = 0.5 * (plan->q_end.q2 - plan->q_start.q2) / t_seg,
        .q3 = 0.5 * (plan->q_end.q3 - plan->q_start.q3) / t_seg,
        .q4 = 0.5 * (plan->q_end.q4 - plan->q_start.q4) / t_seg,
    };

    if (tau <= 0.5) {
      cubic_hermite_joint(&plan->q_start, &plan->q_mid, &zero_v, &v_mid,
                          2.0 * tau, t_seg, &out->q_ref, &out->dq_ref);
    } else {
      cubic_hermite_joint(&plan->q_mid, &plan->q_end, &v_mid, &zero_v,
                          2.0 * tau - 1.0, t_seg, &out->q_ref, &out->dq_ref);
    }
  }

  // Tinh dong hoc thuan bang component foward_kinematic cua ban de giam sat
  robot_fk_config_t fk_cfg = {
      .l0 = cfg->geom.l0,
      .l1 = cfg->geom.l1,
      .l2 = cfg->geom.l2,
      .l3 = cfg->geom.l3,
      .k = cfg->geom.k,
  };
  robot_fk_result_t fk_res;
  esp_err_t err = robot_fk_calculate(&fk_cfg, &out->q_ref, &fk_res);
  if (err != ESP_OK) {
    out->valid = false;
    return err;
  }

  out->p_ref.x = fk_res.position.x;
  out->p_ref.y = fk_res.position.y;
  out->p_ref.z = fk_res.position.z;
  out->p_ref.phi = out->q_ref.q1 + out->q_ref.q2 + out->q_ref.q4;

  // Van toc dau cong tac: v = J(q) * dq (cung cong thuc ForwardKinematics4D)
  double q1r = deg_to_rad(out->q_ref.q1);
  double q12r = deg_to_rad(out->q_ref.q1 + out->q_ref.q2);
  double dq1r = deg_to_rad(out->dq_ref.q1);
  double dq12r = deg_to_rad(out->dq_ref.q1 + out->dq_ref.q2);
  out->v_ref.x =
      -cfg->geom.l1 * sin(q1r) * dq1r - cfg->geom.l2 * sin(q12r) * dq12r;
  out->v_ref.y =
      cfg->geom.l1 * cos(q1r) * dq1r + cfg->geom.l2 * cos(q12r) * dq12r;
  out->v_ref.z = out->dq_ref.q3;
  out->v_ref.phi = out->dq_ref.q1 + out->dq_ref.q2 + out->dq_ref.q4;

  out->valid = true;
  return ESP_OK;
}

esp_err_t traj_pnp_plan(const traj_config_t *cfg,
                        const robot_ik_target_t *p_pick,
                        const robot_ik_target_t *p_place,
                        const robot_joint_state_t *q_current, double z_safe,
                        double t_z, double t_xy, traj_pnp_t *pnp) {
  if (cfg == NULL || p_pick == NULL || p_place == NULL || pnp == NULL) {
    return ESP_ERR_INVALID_ARG;
  }

  memset(pnp, 0, sizeof(*pnp));
  pnp->cfg = *cfg;

  robot_ik_target_t p_pick_up = {p_pick->x, p_pick->y, z_safe, p_pick->phi};
  robot_ik_target_t p_place_up = {p_place->x, p_place->y, z_safe, p_place->phi};

  // Chang 0: Nang Z len z_safe
  esp_err_t err =
      traj_plan_p2p(cfg, p_pick, &p_pick_up, q_current, t_z, &pnp->stages[0]);
  if (err != ESP_OK)
    return err;

  // Chang 1: Di chuyen ngang tai z_safe (noi tiep tu q_end cua chang 0)
  err = traj_plan_p2p(cfg, &p_pick_up, &p_place_up, &pnp->stages[0].q_end, t_xy,
                      &pnp->stages[1]);
  if (err != ESP_OK)
    return err;

  // Chang 2: Ha Z xuong p_place (noi tiep tu q_end cua chang 1)
  err = traj_plan_p2p(cfg, &p_place_up, p_place, &pnp->stages[1].q_end, t_z,
                      &pnp->stages[2]);
  if (err != ESP_OK)
    return err;

  pnp->stage_t0[0] = 0.0;
  pnp->stage_t0[1] = t_z;
  pnp->stage_t0[2] = t_z + t_xy;
  pnp->total_duration = t_z + t_xy + t_z;
  pnp->valid = true;
  return ESP_OK;
}

esp_err_t traj_pnp_eval(const traj_pnp_t *pnp, double t_elapsed,
                        traj_point_t *out, bool *finished) {
  if (pnp == NULL || out == NULL) {
    return ESP_ERR_INVALID_ARG;
  }
  if (!pnp->valid) {
    out->valid = false;
    return ESP_ERR_INVALID_STATE;
  }

  if (finished != NULL) {
    *finished = (t_elapsed >= pnp->total_duration);
  }

  int idx = 0;
  if (t_elapsed >= pnp->stage_t0[2]) {
    idx = 2;
  } else if (t_elapsed >= pnp->stage_t0[1]) {
    idx = 1;
  }

  double t_local = t_elapsed - pnp->stage_t0[idx];
  return traj_eval(&pnp->cfg, &pnp->stages[idx], t_local, out);
}

// ============================================================================
// TUONG THICH Trajectory_PointtoPoint.txt
// ============================================================================

#define TRAJ_TOL 1e-6 // = tol trong file MATLAB

static bool target_differs(const robot_ik_target_t *a,
                           const robot_ik_target_t *b) {
  return fabs(a->x - b->x) > TRAJ_TOL || fabs(a->y - b->y) > TRAJ_TOL ||
         fabs(a->z - b->z) > TRAJ_TOL || fabs(a->phi - b->phi) > TRAJ_TOL;
}

static bool target_finite(const robot_ik_target_t *p) {
  return isfinite(p->x) && isfinite(p->y) && isfinite(p->z) && isfinite(p->phi);
}

void traj_p2p_state_init(traj_p2p_state_t *st) {
  if (st == NULL)
    return;
  memset(st, 0, sizeof(*st));
  st->last_t0 = -1.0;
  st->last_tf = -1.0;
  st->last_err = ESP_OK;
}

esp_err_t traj_p2p_step(const traj_config_t *cfg, traj_p2p_state_t *st,
                        double t, const robot_ik_target_t *P0,
                        const robot_ik_target_t *Pf,
                        const robot_ik_target_t *V0,
                        const robot_ik_target_t *Vf, double t0, double tf,
                        const robot_joint_state_t *q_hint, traj_point_t *out) {
  if (cfg == NULL || st == NULL || P0 == NULL || Pf == NULL || out == NULL) {
    return ESP_ERR_INVALID_ARG;
  }

  // Dau ra mac dinh (giong MATLAB): q_ref = 0, V_ref = 0, P_ref = P0
  memset(out, 0, sizeof(*out));
  out->p_ref = *P0;

  // MATLAB khong dung V0, Vf (luon noi suy voi van toc dau/cuoi = 0)
  (void)V0;
  (void)Vf;

  if (!isfinite(t) || !isfinite(t0) || !isfinite(tf)) {
    return ESP_ERR_INVALID_ARG;
  }
  double T = tf - t0;
  if (T <= TRAJ_TOL) {
    return ESP_ERR_INVALID_ARG;
  }

  // PHA 1: chi lap ke hoach khi co lenh moi
  bool is_new_cmd = !st->has_plan || target_differs(P0, &st->last_P0) ||
                    target_differs(Pf, &st->last_Pf) ||
                    fabs(t0 - st->last_t0) > TRAJ_TOL ||
                    fabs(tf - st->last_tf) > TRAJ_TOL;
  if (is_new_cmd) {
    st->last_P0 = *P0;
    st->last_Pf = *Pf;
    st->last_t0 = t0;
    st->last_tf = tf;
    st->has_plan = true;
    st->last_err = traj_plan_p2p(cfg, P0, Pf, q_hint, T, &st->plan);
    st->cached_valid = (st->last_err == ESP_OK);
  }

  if (!st->cached_valid) {
    return (st->last_err != ESP_OK) ? st->last_err : ESP_ERR_INVALID_STATE;
  }

  // PHA 2: noi suy thoi gian thuc (t ngoai [t0, tf] duoc kep ve 2 dau)
  return traj_eval(cfg, &st->plan, t - t0, out);
}

// ============================================================================
// TUONG THICH MultiPoint_Sequencer(t).txt
// ============================================================================

static void seq_recalc(traj_seq_t *seq) {
  seq->cycle_T = seq->t_z + seq->t_xy + seq->t_z;
  seq->total_T = (seq->num_pts > 1) ? (seq->num_pts - 1) * seq->cycle_T : 0.0;
}

// Diem dau / cuoi cua chang `stage` trong cap diem `segment`
static void seq_stage_points(const traj_seq_t *seq, int segment, int stage,
                             robot_ik_target_t *p0, robot_ik_target_t *pf) {
  const robot_ik_target_t *cur = &seq->points[segment];
  const robot_ik_target_t *next = &seq->points[segment + 1];
  robot_ik_target_t cur_up = {cur->x, cur->y, seq->z_safe, cur->phi};
  robot_ik_target_t next_up = {next->x, next->y, seq->z_safe, next->phi};

  if (stage == 0) { // Nhac thang dung len z_safe
    *p0 = *cur;
    *pf = cur_up;
  } else if (stage == 1) { // Di chuyen ngang o do cao an toan
    *p0 = cur_up;
    *pf = next_up;
  } else { // Ha thang dung xuong diem muc tieu
    *p0 = next_up;
    *pf = *next;
  }
}

static double joint_gap(const robot_joint_state_t *a,
                        const robot_joint_state_t *b) {
  double g = fabs(a->q1 - b->q1);
  g = fmax(g, fabs(a->q2 - b->q2));
  g = fmax(g, fabs(a->q3 - b->q3));
  g = fmax(g, fabs(a->q4 - b->q4));
  return g;
}

esp_err_t traj_seq_init(traj_seq_t *seq, const traj_config_t *cfg,
                        const robot_ik_target_t *home, double z_safe,
                        double t_z, double t_xy) {
  if (seq == NULL || cfg == NULL || home == NULL) {
    return ESP_ERR_INVALID_ARG;
  }
  if (!target_finite(home) || !isfinite(z_safe) || !isfinite(t_z) ||
      !isfinite(t_xy) || t_z <= TRAJ_EPS || t_xy <= TRAJ_EPS) {
    return ESP_ERR_INVALID_ARG;
  }

  memset(seq, 0, sizeof(*seq));
  seq->cfg = *cfg;
  seq->points[0] = *home;
  seq->num_pts = 1;
  seq->z_safe = z_safe;
  seq->t_z = t_z;
  seq->t_xy = t_xy;
  seq->fail_index = -1;
  seq_recalc(seq);
  return ESP_OK;
}

esp_err_t traj_seq_add_point(traj_seq_t *seq, const robot_ik_target_t *p) {
  if (seq == NULL || p == NULL || !target_finite(p) || seq->num_pts < 1) {
    return ESP_ERR_INVALID_ARG;
  }
  if (seq->num_pts >= TRAJ_SEQ_MAX_POINTS) {
    return ESP_ERR_NO_MEM;
  }
  seq->points[seq->num_pts++] = *p;
  seq->planned = false;
  seq->fail_index = -1;
  seq_recalc(seq);
  return ESP_OK;
}

esp_err_t traj_seq_stage_at(const traj_seq_t *seq, double t,
                            traj_stage_t *out) {
  if (seq == NULL || out == NULL || !isfinite(t)) {
    return ESP_ERR_INVALID_ARG;
  }
  if (seq->num_pts < 2) {
    return ESP_ERR_INVALID_STATE;
  }

  memset(out, 0, sizeof(*out));
  int last_seg = seq->num_pts - 2;

  // Het hanh trinh: giu nguyen robot tai diem cuoi cung
  if (t >= seq->total_T) {
    out->P0 = seq->points[seq->num_pts - 1];
    out->Pf = out->P0;
    out->t0 = seq->total_T - seq->t_z;
    out->tf = seq->total_T;
    out->segment = last_seg;
    out->stage = 2;
    out->plan_index = 3 * last_seg + 2;
    out->holding = true;
    return ESP_OK;
  }

  double t_c = (t < 0.0) ? 0.0 : t; // bao ve t < 0
  int seg = (int)floor(t_c / seq->cycle_T);
  if (seg > last_seg)
    seg = last_seg;

  double t_base = seg * seq->cycle_T;
  double t_local = t_c - t_base;

  int stage;
  if (t_local < seq->t_z) {
    stage = 0;
    out->t0 = t_base;
    out->tf = t_base + seq->t_z;
  } else if (t_local < (seq->t_z + seq->t_xy)) {
    stage = 1;
    out->t0 = t_base + seq->t_z;
    out->tf = t_base + seq->t_z + seq->t_xy;
  } else {
    stage = 2;
    out->t0 = t_base + seq->t_z + seq->t_xy;
    out->tf = t_base + seq->cycle_T;
  }

  seq_stage_points(seq, seg, stage, &out->P0, &out->Pf);
  out->segment = seg;
  out->stage = stage;
  out->plan_index = 3 * seg + stage;
  out->holding = false;
  return ESP_OK;
}

esp_err_t traj_seq_plan(traj_seq_t *seq, const robot_joint_state_t *q_current) {
  if (seq == NULL) {
    return ESP_ERR_INVALID_ARG;
  }
  seq->planned = false;
  seq->fail_index = -1;
  if (seq->num_pts < 2) {
    return ESP_ERR_INVALID_STATE;
  }

  memset(seq->stages, 0, sizeof(seq->stages));

  robot_joint_state_t prev_end = {0.0, 0.0, 0.0, 0.0};
  const robot_joint_state_t *hint = q_current;
  int n_stages = 3 * (seq->num_pts - 1);

  for (int idx = 0; idx < n_stages; ++idx) {
    int seg = idx / 3;
    int stage = idx % 3;
    robot_ik_target_t p0, pf;
    seq_stage_points(seq, seg, stage, &p0, &pf);
    double dur = (stage == 1) ? seq->t_xy : seq->t_z;

    esp_err_t err =
        traj_plan_p2p(&seq->cfg, &p0, &pf, hint, dur, &seq->stages[idx]);
    if (err != ESP_OK) {
      seq->fail_index = idx;
      return err;
    }

    // Chang sau phai bat dau dung o khop cuoi cua chang truoc
    if (idx > 0 && joint_gap(&prev_end, &seq->stages[idx].q_start) > TRAJ_TOL) {
      seq->fail_index = idx;
      return ESP_ERR_INVALID_STATE;
    }
    prev_end = seq->stages[idx].q_end;
    hint = &prev_end;
  }

  seq->planned = true;
  return ESP_OK;
}

esp_err_t traj_seq_eval(const traj_seq_t *seq, double t, traj_point_t *out,
                        bool *finished) {
  if (seq == NULL || out == NULL) {
    return ESP_ERR_INVALID_ARG;
  }
  if (finished != NULL) {
    *finished = false;
  }
  if (!seq->planned) {
    out->valid = false;
    return ESP_ERR_INVALID_STATE;
  }

  traj_stage_t st;
  esp_err_t err = traj_seq_stage_at(seq, t, &st);
  if (err != ESP_OK) {
    out->valid = false;
    return err;
  }
  if (finished != NULL) {
    *finished = (t >= seq->total_T);
  }

  double t_c = (t < 0.0) ? 0.0 : t;
  return traj_eval(&seq->cfg, &seq->stages[st.plan_index], t_c - st.t0, out);
}