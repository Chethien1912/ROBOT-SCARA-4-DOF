/*
 * Test thu vien quy hoach quy dao tren may tinh (khong can ESP-IDF, khong can
 * board): traj_p2p_step (Trajectory_PointtoPoint), traj_seq_* (MultiPoint_
 * Sequencer), van toc dau cong tac, noi tiep nhanh IK giua cac chang.
 *
 *   ./test_traj          chay bo test, tra ve 0 neu dat
 */
#include "traj.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static int g_checks = 0;
static int g_fail = 0;

#define CHECK(cond, ...)                                                       \
  do {                                                                         \
    g_checks++;                                                                \
    if (!(cond)) {                                                             \
      g_fail++;                                                                \
      printf("  [FAIL] %s:%d  ", __FILE__, __LINE__);                          \
      printf(__VA_ARGS__);                                                     \
      printf("\n");                                                            \
    }                                                                          \
  } while (0)

#define NEAR(a, b, tol) (fabs((a) - (b)) <= (tol))

static const robot_ik_config_t GEOM = {
    .l0 = 274.0, .l1 = 210.0, .l2 = 175.0, .l3 = 47.0, .k = 76.0};

// Chuoi demo lay tu MultiPoint_Sequencer(t).txt
static const robot_ik_target_t HOME = {385.0, 0.0, 110.0, 0.0};
static const robot_ik_target_t WP[4] = {{-128.0, 252.0, 50.0, 0.0},
                                        {0.0, -252.0, 50.0, 0.0},
                                        {0.0, -385.0, 10.0, 0.0},
                                        {385.0, 0.0, 110.0, 0.0}};
#define Z_SAFE 110.0
#define T_Z 1.5
#define T_XY 5.0

static traj_seq_t g_seq; // ~5 KB: de static

static void make_cfg(traj_config_t *cfg) { traj_config_init(cfg, &GEOM); }

static void build_demo_seq(traj_seq_t *seq) {
  traj_config_t cfg;
  make_cfg(&cfg);
  if (traj_seq_init(seq, &cfg, &HOME, Z_SAFE, T_Z, T_XY) != ESP_OK) {
    printf("traj_seq_init loi\n");
    return;
  }
  for (int i = 0; i < 4; ++i) {
    if (traj_seq_add_point(seq, &WP[i]) != ESP_OK) {
      printf("traj_seq_add_point loi\n");
    }
  }
}

// ---------------------------------------------------------------------------
static void test_p2p_step(void) {
  printf("[1] traj_p2p_step (Trajectory_PointtoPoint)\n");
  traj_config_t cfg;
  make_cfg(&cfg);
  traj_p2p_state_t st;
  traj_p2p_state_init(&st);

  robot_ik_target_t P0 = {385.0, 0.0, 110.0, 0.0};
  robot_ik_target_t Pf = {-128.0, 252.0, 50.0, 0.0};
  robot_ik_target_t Z = {0, 0, 0, 0};
  traj_point_t o;

  // Dau chang
  esp_err_t err =
      traj_p2p_step(&cfg, &st, 2.0, &P0, &Pf, &Z, &Z, 2.0, 7.0, NULL, &o);
  CHECK(err == ESP_OK && o.valid, "dau chang err=%d", err);
  CHECK(NEAR(o.p_ref.x, P0.x, 1e-6) && NEAR(o.p_ref.y, P0.y, 1e-6) &&
            NEAR(o.p_ref.z, P0.z, 1e-6) && NEAR(o.p_ref.phi, P0.phi, 1e-6),
        "p_ref dau != P0 (%.6f %.6f %.6f %.6f)", o.p_ref.x, o.p_ref.y,
        o.p_ref.z, o.p_ref.phi);
  CHECK(NEAR(o.v_ref.x, 0, 1e-9) && NEAR(o.v_ref.y, 0, 1e-9) &&
            NEAR(o.v_ref.phi, 0, 1e-9),
        "van toc dau chang khac 0");

  // Cuoi chang
  err = traj_p2p_step(&cfg, &st, 7.0, &P0, &Pf, &Z, &Z, 2.0, 7.0, NULL, &o);
  CHECK(err == ESP_OK && o.valid, "cuoi chang err=%d", err);
  CHECK(NEAR(o.p_ref.x, Pf.x, 1e-6) && NEAR(o.p_ref.y, Pf.y, 1e-6) &&
            NEAR(o.p_ref.z, Pf.z, 1e-6) && NEAR(o.p_ref.phi, Pf.phi, 1e-6),
        "p_ref cuoi != Pf (%.6f %.6f %.6f %.6f)", o.p_ref.x, o.p_ref.y,
        o.p_ref.z, o.p_ref.phi);
  CHECK(NEAR(o.v_ref.x, 0, 1e-9) && NEAR(o.v_ref.y, 0, 1e-9),
        "van toc cuoi != 0");

  // Ngoai [t0, tf] bi kep
  traj_point_t a, b;
  traj_p2p_step(&cfg, &st, -100.0, &P0, &Pf, &Z, &Z, 2.0, 7.0, NULL, &a);
  traj_p2p_step(&cfg, &st, 2.0, &P0, &Pf, &Z, &Z, 2.0, 7.0, NULL, &b);
  CHECK(NEAR(a.q_ref.q1, b.q_ref.q1, 1e-12), "t < t0 khong kep ve t0");
  traj_p2p_step(&cfg, &st, 1e6, &P0, &Pf, &Z, &Z, 2.0, 7.0, NULL, &a);
  CHECK(NEAR(a.p_ref.x, Pf.x, 1e-6), "t > tf khong kep ve tf");

  // V0, Vf co the NULL
  err = traj_p2p_step(&cfg, &st, 4.0, &P0, &Pf, NULL, NULL, 2.0, 7.0, NULL, &o);
  CHECK(err == ESP_OK, "V0/Vf NULL loi %d", err);

  // T <= tol -> loi, P_ref = P0, q_ref = 0
  err = traj_p2p_step(&cfg, &st, 4.0, &P0, &Pf, &Z, &Z, 3.0, 3.0, NULL, &o);
  CHECK(err == ESP_ERR_INVALID_ARG && !o.valid, "T=0 phai INVALID_ARG");
  CHECK(NEAR(o.p_ref.x, P0.x, 1e-12) && NEAR(o.q_ref.q1, 0, 1e-12),
        "dau ra mac dinh khi loi sai");

  // Diem dich ngoai tam voi (r = 500 > 385): loi, nho den khi co lenh moi
  robot_ik_target_t Far = {500.0, 0.0, 50.0, 0.0};
  err = traj_p2p_step(&cfg, &st, 4.0, &P0, &Far, &Z, &Z, 0.0, 5.0, NULL, &o);
  CHECK(err == ESP_ERR_NOT_FOUND && !o.valid, "ngoai vung lam viec err=%d",
        err);
  err = traj_p2p_step(&cfg, &st, 4.5, &P0, &Far, &Z, &Z, 0.0, 5.0, NULL, &o);
  CHECK(err == ESP_ERR_NOT_FOUND && !o.valid, "loi khong duoc nho");
  err = traj_p2p_step(&cfg, &st, 4.5, &P0, &Pf, &Z, &Z, 0.0, 5.0, NULL, &o);
  CHECK(err == ESP_OK && o.valid, "lenh moi sau loi phai lap lai ke hoach");

  // Doi tham so thoi gian cung la lenh moi (T khac -> quy dao khac)
  traj_point_t c1, c2;
  traj_p2p_step(&cfg, &st, 2.5, &P0, &Pf, &Z, &Z, 0.0, 5.0, NULL, &c1);
  traj_p2p_step(&cfg, &st, 2.5, &P0, &Pf, &Z, &Z, 0.0, 10.0, NULL, &c2);
  CHECK(!NEAR(c1.q_ref.q1, c2.q_ref.q1, 1e-6), "doi tf khong lap lai ke hoach");

  CHECK(traj_p2p_step(NULL, &st, 0, &P0, &Pf, &Z, &Z, 0, 1, NULL, &o) ==
            ESP_ERR_INVALID_ARG,
        "NULL cfg");
}

// ---------------------------------------------------------------------------
static void test_velocity_jacobian(void) {
  printf("[2] v_ref = J(q) * dq (so voi dao ham so cua p_ref)\n");
  traj_config_t cfg;
  make_cfg(&cfg);
  robot_ik_target_t P0 = {385.0, 0.0, 110.0, 0.0};
  robot_ik_target_t Pf = {-128.0, 252.0, 50.0, 0.0};
  traj_plan_t plan;
  esp_err_t err = traj_plan_p2p(&cfg, &P0, &Pf, NULL, 5.0, &plan);
  CHECK(err == ESP_OK, "plan loi %d", err);
  if (err != ESP_OK)
    return;

  const double h = 1e-4;
  double fr[] = {0.1, 0.37, 0.5, 0.81, 0.95};
  for (unsigned i = 0; i < sizeof(fr) / sizeof(fr[0]); ++i) {
    double t = fr[i] * 5.0;
    traj_point_t m, p, n;
    traj_eval(&cfg, &plan, t, &m);
    traj_eval(&cfg, &plan, t - h, &p);
    traj_eval(&cfg, &plan, t + h, &n);
    double nvx = (n.p_ref.x - p.p_ref.x) / (2 * h);
    double nvy = (n.p_ref.y - p.p_ref.y) / (2 * h);
    double nvz = (n.p_ref.z - p.p_ref.z) / (2 * h);
    double nvp = (n.p_ref.phi - p.p_ref.phi) / (2 * h);
    CHECK(NEAR(m.v_ref.x, nvx, 0.02) && NEAR(m.v_ref.y, nvy, 0.02) &&
              NEAR(m.v_ref.z, nvz, 0.02) && NEAR(m.v_ref.phi, nvp, 0.02),
          "t=%.2f v_ref=(%.3f %.3f %.3f %.3f) so=(%.3f %.3f %.3f %.3f)", t,
          m.v_ref.x, m.v_ref.y, m.v_ref.z, m.v_ref.phi, nvx, nvy, nvz, nvp);
  }
}

// ---------------------------------------------------------------------------
static void check_stage(const traj_seq_t *s, double t, int seg, int stage,
                        double t0, double tf, const robot_ik_target_t *P0,
                        const robot_ik_target_t *Pf, bool holding) {
  traj_stage_t st;
  esp_err_t err = traj_seq_stage_at(s, t, &st);
  CHECK(err == ESP_OK, "stage_at(%.3f) err=%d", t, err);
  if (err != ESP_OK)
    return;
  CHECK(st.segment == seg && st.stage == stage && st.holding == holding &&
            st.plan_index == 3 * seg + stage,
        "t=%.3f seg=%d stage=%d idx=%d hold=%d (mong doi %d %d)", t, st.segment,
        st.stage, st.plan_index, st.holding, seg, stage);
  CHECK(NEAR(st.t0, t0, 1e-9) && NEAR(st.tf, tf, 1e-9),
        "t=%.3f t0=%.4f tf=%.4f (mong doi %.4f %.4f)", t, st.t0, st.tf, t0, tf);
  CHECK(NEAR(st.P0.x, P0->x, 1e-9) && NEAR(st.P0.y, P0->y, 1e-9) &&
            NEAR(st.P0.z, P0->z, 1e-9) && NEAR(st.P0.phi, P0->phi, 1e-9),
        "t=%.3f P0 sai", t);
  CHECK(NEAR(st.Pf.x, Pf->x, 1e-9) && NEAR(st.Pf.y, Pf->y, 1e-9) &&
            NEAR(st.Pf.z, Pf->z, 1e-9) && NEAR(st.Pf.phi, Pf->phi, 1e-9),
        "t=%.3f Pf sai", t);
  CHECK(NEAR(st.V0.x, 0, 0) && NEAR(st.Vf.phi, 0, 0), "V0/Vf != 0");
}

static void test_sequencer_stages(void) {
  printf("[3] traj_seq_stage_at (MultiPoint_Sequencer)\n");
  build_demo_seq(&g_seq);
  const double cyc = T_Z + T_XY + T_Z; // 8 s / cap diem
  CHECK(g_seq.num_pts == 5, "num_pts=%d", g_seq.num_pts);
  CHECK(NEAR(g_seq.cycle_T, cyc, 1e-12) && NEAR(g_seq.total_T, 4 * cyc, 1e-12),
        "cycle=%.3f total=%.3f", g_seq.cycle_T, g_seq.total_T);

  robot_ik_target_t h_up = {385.0, 0.0, Z_SAFE, 0.0};
  robot_ik_target_t w0_up = {-128.0, 252.0, Z_SAFE, 0.0};
  robot_ik_target_t w1_up = {0.0, -252.0, Z_SAFE, 0.0};
  robot_ik_target_t w2_up = {0.0, -385.0, Z_SAFE, 0.0};
  robot_ik_target_t w3_up = {385.0, 0.0, Z_SAFE, 0.0};

  // Cap 0: Home -> WP0
  check_stage(&g_seq, 0.0, 0, 0, 0.0, T_Z, &HOME, &h_up, false);
  check_stage(&g_seq, 1.49, 0, 0, 0.0, T_Z, &HOME, &h_up, false);
  check_stage(&g_seq, 1.5, 0, 1, T_Z, T_Z + T_XY, &h_up, &w0_up, false);
  check_stage(&g_seq, 6.49, 0, 1, T_Z, T_Z + T_XY, &h_up, &w0_up, false);
  check_stage(&g_seq, 6.5, 0, 2, T_Z + T_XY, cyc, &w0_up, &WP[0], false);
  check_stage(&g_seq, 7.99, 0, 2, T_Z + T_XY, cyc, &w0_up, &WP[0], false);
  // Cap 1: WP0 -> WP1
  check_stage(&g_seq, 8.0, 1, 0, cyc, cyc + T_Z, &WP[0], &w0_up, false);
  check_stage(&g_seq, 9.5, 1, 1, cyc + T_Z, cyc + T_Z + T_XY, &w0_up, &w1_up,
              false);
  check_stage(&g_seq, 15.0, 1, 2, cyc + T_Z + T_XY, 2 * cyc, &w1_up, &WP[1],
              false);
  // Cap 2, 3
  check_stage(&g_seq, 16.0, 2, 0, 2 * cyc, 2 * cyc + T_Z, &WP[1], &w1_up,
              false);
  check_stage(&g_seq, 24.0, 3, 0, 3 * cyc, 3 * cyc + T_Z, &WP[2], &w2_up,
              false);
  check_stage(&g_seq, 30.0, 3, 1, 3 * cyc + T_Z, 3 * cyc + T_Z + T_XY, &w2_up,
              &w3_up, false);
  check_stage(&g_seq, 31.0, 3, 2, 3 * cyc + T_Z + T_XY, 4 * cyc, &w3_up, &WP[3],
              false);
  // Het hanh trinh: giu diem cuoi, t0 = total - t_z
  check_stage(&g_seq, 32.0, 3, 2, 4 * cyc - T_Z, 4 * cyc, &WP[3], &WP[3], true);
  check_stage(&g_seq, 1000.0, 3, 2, 4 * cyc - T_Z, 4 * cyc, &WP[3], &WP[3],
              true);
  // t < 0 bi kep ve 0
  check_stage(&g_seq, -5.0, 0, 0, 0.0, T_Z, &HOME, &h_up, false);

  traj_stage_t st;
  CHECK(traj_seq_stage_at(&g_seq, NAN, &st) == ESP_ERR_INVALID_ARG, "NaN");
  CHECK(traj_seq_stage_at(NULL, 0, &st) == ESP_ERR_INVALID_ARG, "NULL seq");

  traj_seq_t *empty = &g_seq;
  traj_config_t cfg;
  make_cfg(&cfg);
  traj_seq_init(empty, &cfg, &HOME, Z_SAFE, T_Z, T_XY);
  CHECK(traj_seq_stage_at(empty, 0.0, &st) == ESP_ERR_INVALID_STATE,
        "chua co diem muc tieu phai INVALID_STATE");
}

// ---------------------------------------------------------------------------
static void test_sequence_run(void) {
  printf("[4] traj_seq_plan / traj_seq_eval: chuoi demo day du\n");
  build_demo_seq(&g_seq);
  traj_point_t o;
  bool fin = true;
  CHECK(traj_seq_eval(&g_seq, 0.0, &o, &fin) == ESP_ERR_INVALID_STATE && !fin,
        "eval truoc plan phai INVALID_STATE");

  esp_err_t err = traj_seq_plan(&g_seq, NULL);
  CHECK(err == ESP_OK, "plan err=%d fail_index=%d", err, g_seq.fail_index);
  if (err != ESP_OK)
    return;

  // Dung o moi diem muc tieu tai t = k * cycle
  const double cyc = T_Z + T_XY + T_Z;
  for (int k = 0; k <= 4; ++k) {
    const robot_ik_target_t *w = (k == 0) ? &HOME : &WP[k - 1];
    err = traj_seq_eval(&g_seq, k * cyc, &o, &fin);
    CHECK(err == ESP_OK, "eval k=%d err=%d", k, err);
    CHECK(NEAR(o.p_ref.x, w->x, 1e-6) && NEAR(o.p_ref.y, w->y, 1e-6) &&
              NEAR(o.p_ref.z, w->z, 1e-6) && NEAR(o.p_ref.phi, w->phi, 1e-6),
          "k=%d p=(%.6f %.6f %.6f %.6f)", k, o.p_ref.x, o.p_ref.y, o.p_ref.z,
          o.p_ref.phi);
    CHECK(NEAR(o.v_ref.x, 0, 1e-9) && NEAR(o.v_ref.y, 0, 1e-9) &&
              NEAR(o.v_ref.z, 0, 1e-9) && NEAR(o.v_ref.phi, 0, 1e-9),
          "k=%d dung chua hoan toan", k);
  }

  // Quet 1 ms: lien tuc, trong gioi han khop, Z khong vuot z_safe khi di ngang
  robot_joint_state_t prev = {0, 0, 0, 0};
  bool have_prev = false;
  double max_step = 0.0;
  int limit_viol = 0, hi_viol = 0, nan_cnt = 0;
  for (int i = 0; i <= 32000; ++i) {
    double t = i * 0.001;
    err = traj_seq_eval(&g_seq, t, &o, &fin);
    if (err != ESP_OK || !o.valid) {
      nan_cnt++;
      continue;
    }
    if (o.q_ref.q1 < Q1_MIN - 1e-9 || o.q_ref.q1 > Q1_MAX + 1e-9 ||
        o.q_ref.q2 < Q2_MIN - 1e-9 || o.q_ref.q2 > Q2_MAX + 1e-9 ||
        o.q_ref.q3 < Q3_MIN - 1e-9 || o.q_ref.q3 > Q3_MAX + 1e-9 ||
        o.q_ref.q4 < Q4_MIN - 1e-9 || o.q_ref.q4 > Q4_MAX + 1e-9) {
      limit_viol++;
    }
    traj_stage_t st;
    traj_seq_stage_at(&g_seq, t, &st);
    if (st.stage == 1 && fabs(o.p_ref.z - Z_SAFE) > 1e-6) {
      hi_viol++;
    }
    if (have_prev) {
      double s =
          fmax(fmax(fabs(o.q_ref.q1 - prev.q1), fabs(o.q_ref.q2 - prev.q2)),
               fmax(fabs(o.q_ref.q3 - prev.q3), fabs(o.q_ref.q4 - prev.q4)));
      if (s > max_step)
        max_step = s;
    }
    prev = o.q_ref;
    have_prev = true;
  }
  CHECK(nan_cnt == 0, "%d mau eval loi", nan_cnt);
  CHECK(limit_viol == 0, "%d mau vuot gioi han khop", limit_viol);
  CHECK(hi_viol == 0, "%d mau di ngang khong o z_safe", hi_viol);
  // Nhanh nhat la Z 110 -> 10 mm trong 1.5 s: dinh 1.5*100/1.5 = 100 mm/s,
  // tuc 0.1 mm / ms. Nhay khop (sai nhanh IK...) se la hang chuc do.
  CHECK(max_step < 0.11, "buoc khop lon nhat 1 ms = %.5f", max_step);
  printf("    buoc khop lon nhat trong 1 ms = %.5f (deg|mm)\n", max_step);

  // finished
  traj_seq_eval(&g_seq, 31.999, &o, &fin);
  CHECK(!fin, "finished sai tai 31.999");
  traj_seq_eval(&g_seq, 32.0, &o, &fin);
  CHECK(fin, "finished sai tai 32.0");

  // Them diem moi -> huy ke hoach
  CHECK(traj_seq_add_point(&g_seq, &WP[0]) == ESP_OK && !g_seq.planned,
        "them diem phai huy ke hoach");
}

// ---------------------------------------------------------------------------
static void test_sequence_errors_and_branches(void) {
  printf("[5] loi, tran bo nho, noi tiep nhanh IK\n");
  traj_config_t cfg;
  make_cfg(&cfg);

  // Diem ngoai vung lam viec -> plan loi, bao dung chang
  traj_seq_init(&g_seq, &cfg, &HOME, Z_SAFE, T_Z, T_XY);
  robot_ik_target_t ok = {300.0, 100.0, 50.0, 0.0};
  robot_ik_target_t bad = {600.0, 0.0, 50.0, 0.0};
  traj_seq_add_point(&g_seq, &ok);
  traj_seq_add_point(&g_seq, &bad);
  esp_err_t err = traj_seq_plan(&g_seq, NULL);
  CHECK(err == ESP_ERR_NOT_FOUND && !g_seq.planned, "err=%d", err);
  // cap 1 chang 0 (Z len tai ok) hop le, chang 1 (di ngang toi `bad`) loi =>
  // chi so 4
  CHECK(g_seq.fail_index == 4, "fail_index=%d (mong doi 4)", g_seq.fail_index);

  // Tran bo nho
  traj_seq_init(&g_seq, &cfg, &HOME, Z_SAFE, T_Z, T_XY);
  esp_err_t last = ESP_OK;
  for (int i = 0; i < TRAJ_SEQ_MAX_POINTS + 2; ++i)
    last = traj_seq_add_point(&g_seq, &ok);
  CHECK(last == ESP_ERR_NO_MEM && g_seq.num_pts == TRAJ_SEQ_MAX_POINTS,
        "tran bo nho: err=%d n=%d", last, g_seq.num_pts);

  // Tham so sai
  CHECK(traj_seq_init(&g_seq, &cfg, &HOME, Z_SAFE, 0.0, T_XY) ==
            ESP_ERR_INVALID_ARG,
        "t_z = 0");
  CHECK(traj_seq_init(&g_seq, &cfg, &HOME, NAN, T_Z, T_XY) ==
            ESP_ERR_INVALID_ARG,
        "z_safe NaN");

  // Diem co 2 nhanh IK hop le: sequence van noi tiep lien tuc
  traj_seq_init(&g_seq, &cfg, &HOME, Z_SAFE, 1.0, 2.0);
  robot_ik_target_t a = {250.0, 50.0, 60.0, 0.0};
  robot_ik_target_t b = {250.0, -50.0, 30.0, 0.0};
  robot_ik_target_t c = {300.0, 0.0, 80.0, 20.0};
  traj_seq_add_point(&g_seq, &a);
  traj_seq_add_point(&g_seq, &b);
  traj_seq_add_point(&g_seq, &c);
  err = traj_seq_plan(&g_seq, NULL);
  CHECK(err == ESP_OK, "plan 2 nhanh err=%d fail=%d", err, g_seq.fail_index);
  if (err == ESP_OK) {
    traj_point_t o;
    robot_joint_state_t prev = {0, 0, 0, 0};
    double max_step = 0;
    for (int i = 0; i <= (int)(g_seq.total_T * 1000); ++i) {
      traj_seq_eval(&g_seq, i * 0.001, &o, NULL);
      if (i > 0) {
        double s = fmax(fabs(o.q_ref.q1 - prev.q1), fabs(o.q_ref.q2 - prev.q2));
        if (s > max_step)
          max_step = s;
      }
      prev = o.q_ref;
    }
    CHECK(max_step < 0.2, "nhay nhanh IK: buoc %.4f", max_step);
  }
}

// ---------------------------------------------------------------------------
static void test_midpoint(void) {
  printf("[6] diem trung gian q2 = 0 (khi cat vung chet)\n");
  // Voi gioi han khop mac dinh, r >= r_min khong the bi cat; de kiem thu nhanh
  // nay nang r_min len 300 mm va dat 2 diem co r = 301 mm.
  traj_config_t cfg;
  make_cfg(&cfg);
  cfg.r_min = 300.0;
  robot_ik_target_t P0 = {301.0, 0.0, 80.0, 0.0};
  robot_ik_target_t Pf = {0.0, -301.0, 60.0, 0.0};
  traj_plan_t plan;
  esp_err_t err = traj_plan_p2p(&cfg, &P0, &Pf, NULL, 4.0, &plan);
  CHECK(err == ESP_OK, "plan err=%d", err);
  if (err != ESP_OK)
    return;
  CHECK(plan.use_mid, "phai chen diem trung gian");
  CHECK(NEAR(plan.q_mid.q2, 0.0, 1e-12), "q_mid.q2 = %.6f", plan.q_mid.q2);

  traj_point_t a, m, b, s, e;
  traj_eval(&cfg, &plan, 2.0 - 1e-7, &a);
  traj_eval(&cfg, &plan, 2.0, &m);
  traj_eval(&cfg, &plan, 2.0 + 1e-7, &b);
  CHECK(NEAR(m.q_ref.q2, 0.0, 1e-6), "q2 tai giua = %.6f", m.q_ref.q2);
  CHECK(NEAR(a.dq_ref.q1, b.dq_ref.q1, 1e-4) &&
            NEAR(a.dq_ref.q2, b.dq_ref.q2, 1e-4) &&
            NEAR(a.dq_ref.q4, b.dq_ref.q4, 1e-4),
        "van toc khong lien tuc tai q_mid");
  traj_eval(&cfg, &plan, 0.0, &s);
  traj_eval(&cfg, &plan, 4.0, &e);
  CHECK(NEAR(s.p_ref.x, P0.x, 1e-6) && NEAR(s.p_ref.y, P0.y, 1e-6), "dau");
  CHECK(NEAR(e.p_ref.x, Pf.x, 1e-6) && NEAR(e.p_ref.y, Pf.y, 1e-6), "cuoi");
  CHECK(NEAR(s.dq_ref.q1, 0, 1e-12) && NEAR(e.dq_ref.q1, 0, 1e-12),
        "dung o 2 dau");
}

int main(int argc, char **argv) {
  (void)argc;
  (void)argv;
  test_p2p_step();
  test_velocity_jacobian();
  test_sequencer_stages();
  test_sequence_run();
  test_sequence_errors_and_branches();
  test_midpoint();

  printf("\n%d kiem tra, %d loi\n", g_checks, g_fail);
  return g_fail == 0 ? 0 : 1;
}
