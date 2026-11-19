/* ============================================================================
 * test_traj.c - KIEM TRA QUY DAO CARTESIAN BAC 5 TREN MAY TINH
 *
 * Chay: components/trajectory/test_host/run.sh
 * Chi kiem tra phan TOAN HOC (traj.c + FK/IK). KHONG kiem tra driver / RS485 /
 * robot that.
 * ============================================================================
 */

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "traj.h"

static int s_fail = 0;
static int s_pass = 0;

#define CHECK(cond, ...)                                                       \
  do {                                                                         \
    if (cond) {                                                                \
      s_pass++;                                                                \
    } else {                                                                   \
      s_fail++;                                                                \
      printf("  FAIL %s:%d: ", __FILE__, __LINE__);                            \
      printf(__VA_ARGS__);                                                     \
      printf("\n");                                                            \
    }                                                                          \
  } while (0)

#define NEAR(a, b, tol) (fabs((a) - (b)) <= (tol))

/* Cau hinh GIONG main.c (hinh hoc, ty so truyen, dau) */
static traj_robot_t robot(void) {
  traj_robot_t r = {
      .ik = {.l0 = 274.0, .l1 = 210.0, .l2 = 175.0, .l3 = 47.0, .k = 76.0},
      .sign = {-1.0, -1.0, 1.0, 1.0},
      .gear = {114.0, 19.8, 2.5, 4.5},
      .q3_mm_per_rev = 20.0,
      .pulse_per_rev = 10000.0,
  };
  return r;
}

/* Gioi han mac dinh cua driver: Axis Max Speed 500000 pps, Acc Time 100 ms */
static traj_limits_t limits(void) {
  traj_limits_t l;

  for (int a = 0; a < TRAJ_AXES; a++) {
    l.max_pps[a] = 500000.0;
    l.acc_pps2[a] = 500000.0 / 0.1;
  }

  l.max_pulse = 134217727.0;
  return l;
}

static traj_pose_t pose(double x, double y, double z, double phi) {
  traj_pose_t p = {x, y, z, phi};
  return p;
}

/* ---- 1. Da thuc bac 5: dieu kien bien ---- */
static void test_quintic_boundary(void) {
  printf("[1] Da thuc bac 5: vi tri / van toc / gia toc o 2 dau\n");

  double T = 2.5, s, sd, sdd;

  traj_quintic(0.0, T, &s, &sd, &sdd);
  CHECK(s == 0.0 && sd == 0.0 && sdd == 0.0, "u=0: %g %g %g", s, sd, sdd);

  traj_quintic(1.0, T, &s, &sd, &sdd);
  CHECK(s == 1.0 && sd == 0.0 && sdd == 0.0, "u=1: %g %g %g", s, sd, sdd);

  // Gan 2 dau: van toc / gia toc -> 0 lien tuc (khong nhay)
  traj_quintic(1e-6, T, &s, &sd, &sdd);
  CHECK(NEAR(sd, 0.0, 1e-8) && NEAR(sdd, 0.0, 1e-3), "u~0+ sd=%g sdd=%g", sd, sdd);

  traj_quintic(1.0 - 1e-6, T, &s, &sd, &sdd);
  CHECK(NEAR(sd, 0.0, 1e-8) && NEAR(sdd, 0.0, 1e-3), "u~1- sd=%g sdd=%g", sd, sdd);

  // Dinh toc do = 1.875 / T tai u = 0.5
  traj_quintic(0.5, T, &s, &sd, &sdd);
  CHECK(NEAR(s, 0.5, 1e-12) && NEAR(sd, 1.875 / T, 1e-12) && NEAR(sdd, 0.0, 1e-12),
        "u=.5: %g %g %g", s, sd, sdd);

  // Ngoai khoang
  traj_quintic(-0.3, T, &s, &sd, &sdd);
  CHECK(s == 0.0 && sd == 0.0 && sdd == 0.0, "u<0");
  traj_quintic(1.7, T, &s, &sd, &sdd);
  CHECK(s == 1.0 && sd == 0.0 && sdd == 0.0, "u>1");
}

/* ---- 2. Doan thang Cartesian + dao ham theo thoi gian ---- */
static void test_segment_line_and_derivatives(void) {
  printf("[2] Doan thang: XYZ thang hang, van toc / gia toc = dao ham\n");

  traj_segment_t seg;
  traj_pose_t pa = pose(250.0, -120.0, 150.0, 10.0);
  traj_pose_t pb = pose(180.0, 130.0, 90.0, 70.0);
  double T = 3.0;

  CHECK(traj_segment_init(&seg, &pa, &pb, T) == ESP_OK, "init");

  traj_ref_t r;

  // Truoc / sau doan
  traj_segment_eval(&seg, -1.0, &r);
  CHECK(r.p.x == pa.x && r.p.phi == pa.phi && r.v.x == 0 && r.a.y == 0, "truoc doan");
  traj_segment_eval(&seg, T + 5.0, &r);
  CHECK(r.p.x == pb.x && r.p.z == pb.z && r.v.phi == 0 && r.a.z == 0, "sau doan");

  // 2 dau: P chinh xac, V = A = 0
  traj_segment_eval(&seg, 0.0, &r);
  CHECK(r.p.x == pa.x && r.p.y == pa.y && r.p.z == pa.z && r.p.phi == pa.phi, "P(0)");
  CHECK(r.v.x == 0 && r.v.y == 0 && r.v.z == 0 && r.v.phi == 0, "V(0)");
  CHECK(r.a.x == 0 && r.a.y == 0 && r.a.z == 0 && r.a.phi == 0, "A(0)");
  traj_segment_eval(&seg, T, &r);
  CHECK(r.p.x == pb.x && r.p.y == pb.y && r.p.z == pb.z && r.p.phi == pb.phi, "P(T)");
  CHECK(r.v.x == 0 && r.a.x == 0 && r.v.phi == 0 && r.a.phi == 0, "V,A(T)");

  // Thang hang: (P - Pa) song song (Pb - Pa); dao ham so tri khop V, A
  double dx = pb.x - pa.x, dy = pb.y - pa.y, dz = pb.z - pa.z;
  double L = sqrt(dx * dx + dy * dy + dz * dz);
  double max_cross = 0.0, max_ev = 0.0, max_ea = 0.0;
  double h = 1e-4;

  for (int i = 1; i < 300; i++) {
    double t = T * i / 300.0;
    traj_ref_t c, p, m;

    traj_segment_eval(&seg, t, &c);
    traj_segment_eval(&seg, t + h, &p);
    traj_segment_eval(&seg, t - h, &m);

    double ex = c.p.x - pa.x, ey = c.p.y - pa.y, ez = c.p.z - pa.z;
    double cx = ey * dz - ez * dy, cy = ez * dx - ex * dz, cz = ex * dy - ey * dx;
    double cross = sqrt(cx * cx + cy * cy + cz * cz) / L; // khoang cach toi duong thang

    if (cross > max_cross) {
      max_cross = cross;
    }

    double vx = (p.p.x - m.p.x) / (2 * h);
    double vphi = (p.p.phi - m.p.phi) / (2 * h);
    double ax = (p.v.x - m.v.x) / (2 * h);
    double aphi = (p.v.phi - m.v.phi) / (2 * h);

    max_ev = fmax(max_ev, fmax(fabs(vx - c.v.x), fabs(vphi - c.v.phi)));
    max_ea = fmax(max_ea, fmax(fabs(ax - c.a.x), fabs(aphi - c.a.phi)));

    // phi dung chung s voi XYZ
    CHECK(NEAR(c.p.phi, pa.phi + c.s * (pb.phi - pa.phi), 1e-9), "phi dung s");
  }

  CHECK(max_cross < 1e-9, "lech duong thang %g mm", max_cross);
  CHECK(max_ev < 1e-5, "V != dP/dt, sai so %g", max_ev);
  CHECK(max_ea < 1e-4, "A != dV/dt, sai so %g", max_ea);

  // Tich phan van toc = quang duong
  double sum = 0.0;
  int n = 20000;

  for (int i = 0; i < n; i++) {
    traj_ref_t c;
    traj_segment_eval(&seg, T * (i + 0.5) / n, &c);
    sum += sqrt(c.v.x * c.v.x + c.v.y * c.v.y + c.v.z * c.v.z) * (T / n);
  }

  CHECK(NEAR(sum, L, 1e-3), "tich phan van toc %g != %g", sum, L);
}

/* ---- 3. Tu choi du lieu sai ---- */
static void test_invalid_input(void) {
  printf("[3] Tu choi thoi gian / du lieu khong hop le\n");

  traj_segment_t seg;
  traj_pose_t a = pose(200, 0, 100, 0), b = pose(250, 50, 100, 10);

  CHECK(traj_segment_init(&seg, &a, &b, 0.0) != ESP_OK, "T=0");
  CHECK(traj_segment_init(&seg, &a, &b, -1.0) != ESP_OK, "T<0");
  CHECK(traj_segment_init(&seg, &a, &b, NAN) != ESP_OK, "T=NaN");
  CHECK(traj_segment_init(&seg, &a, &b, INFINITY) != ESP_OK, "T=Inf");
  CHECK(traj_segment_init(&seg, &a, &b, 1e9) != ESP_OK, "T qua lon");

  traj_pose_t bad = pose(NAN, 0, 0, 0);
  CHECK(traj_segment_init(&seg, &bad, &b, 1.0) != ESP_OK, "Pa NaN");
  bad = pose(0, INFINITY, 0, 0);
  CHECK(traj_segment_init(&seg, &a, &bad, 1.0) != ESP_OK, "Pb Inf");
  bad = pose(0, 0, 0, NAN);
  CHECK(traj_segment_init(&seg, &a, &bad, 1.0) != ESP_OK, "phi NaN");
  CHECK(traj_segment_init(&seg, &a, &b, 1.0) == ESP_OK, "hop le van chap nhan");
}

/* ---- 4. Quy doi khop -> truc -> pulse (ghep q1 + q2) ---- */
static void test_motor_conversion(void) {
  printf("[4] Quy doi khop / truc / pulse, servo2 = q1 + q2\n");

  traj_robot_t r = robot();
  robot_joint_state_t hand = {60.0, 30.0, -20.0, 15.0}; // nhap F 1 60 2 30 3 -20 4 15
  double d[4];

  traj_hand_to_drive(&r, &hand, d);
  CHECK(NEAR(d[0], -60.0, 1e-12), "drive1 = -60, got %g", d[0]);
  CHECK(NEAR(d[1], -90.0, 1e-12), "drive2 = q1+q2 (servo) = -90, got %g", d[1]);
  CHECK(NEAR(d[2], -20.0, 1e-12) && NEAR(d[3], 15.0, 1e-12), "drive3/4");

  // Giong main.c: -90 do * 19.8 = -1782 do motor = -49500 pulse
  CHECK(NEAR(traj_drive_to_pulse(&r, 1, d[1]), -49500.0, 1e-6), "pulse2 %g",
        traj_drive_to_pulse(&r, 1, d[1]));
  // ID1: -60 * 114 = -6840 do = -190000 pulse
  CHECK(NEAR(traj_drive_to_pulse(&r, 0, d[0]), -190000.0, 1e-6), "pulse1");
  // q3: -20 mm / 20 mm/vong * 2.5 * 10000 = -25000 pulse
  CHECK(NEAR(traj_drive_to_pulse(&r, 2, d[2]), -25000.0, 1e-6), "pulse3 %g",
        traj_drive_to_pulse(&r, 2, d[2]));
  // q4: 15 * 4.5 = 67.5 do = 1875 pulse
  CHECK(NEAR(traj_drive_to_pulse(&r, 3, d[3]), 1875.0, 1e-6), "pulse4");

  // Khu ngoai: pulse -> drive -> hand
  double p[4], d2[4];

  for (int a = 0; a < 4; a++) {
    p[a] = traj_drive_to_pulse(&r, a, d[a]);
    d2[a] = traj_pulse_to_drive(&r, a, p[a]);
  }

  robot_joint_state_t back;
  traj_drive_to_hand(&r, d2, &back);
  CHECK(NEAR(back.q1, 60, 1e-9) && NEAR(back.q2, 30, 1e-9) &&
            NEAR(back.q3, -20, 1e-9) && NEAR(back.q4, 15, 1e-9),
        "khu ngoai %g %g %g %g", back.q1, back.q2, back.q3, back.q4);

  // Doi q1 ma khong doi q2: drive2 phai doi theo (q1 + q2)
  robot_joint_state_t h2 = hand;
  h2.q1 = 70.0;
  double d3[4];
  traj_hand_to_drive(&r, &h2, d3);
  CHECK(NEAR(d3[1], -100.0, 1e-12), "drive2 theo q1: %g", d3[1]);

  // Van toc cung phep bien doi: dq1 = 10 do/s, dq2 = 0 -> v2 = v1 (cung drive)
  double dq_drive2 = d3[1] - d[1];
  double dq_drive1 = d3[0] - d[0];
  CHECK(NEAR(dq_drive2, dq_drive1, 1e-12), "van toc servo2 = van toc servo1 khi q2 dung");
}

/* ---- 5. FK <-> IK tren duong thang ---- */
static void test_fk_ik_consistency(void) {
  printf("[5] FK(IK(P)) = P doc theo duong thang, phi = q1+q2+q4\n");

  traj_robot_t r = robot();
  traj_segment_t seg;
  traj_pose_t pa = pose(250.0, -120.0, 150.0, 20.0);
  traj_pose_t pb = pose(180.0, 130.0, 90.0, 80.0);

  CHECK(traj_segment_init(&seg, &pa, &pb, 3.0) == ESP_OK, "init");

  int branch = 0;
  robot_joint_state_t q = {0}, prev = {0};
  double worst = 0.0, worst_phi = 0.0;

  for (int i = 0; i <= 200; i++) {
    traj_ref_t ref;
    traj_segment_eval(&seg, 3.0 * i / 200.0, &ref);

    esp_err_t e = traj_ik_follow(&r.ik, &ref.p, i ? &prev : NULL, &branch, &q);
    CHECK(e == ESP_OK, "IK i=%d err=%d", i, e);

    if (e != ESP_OK) {
      return;
    }

    traj_pose_t back;
    CHECK(traj_pose_from_joint(&r, &q, &back) == ESP_OK, "FK");

    double err = sqrt(pow(back.x - ref.p.x, 2) + pow(back.y - ref.p.y, 2) +
                      pow(back.z - ref.p.z, 2));
    worst = fmax(worst, err);
    worst_phi = fmax(worst_phi, fabs(back.phi - ref.p.phi));
    prev = q;
  }

  CHECK(worst < 1e-9, "FK(IK(P)) lech %g mm", worst);
  CHECK(worst_phi < 1e-9, "phi lech %g do", worst_phi);
}

/* ---- 6. Kiem tra doan hop le: so lieu va dieu kien dau cuoi ---- */
static void test_check_valid_segment(void) {
  printf("[6] traj_check_segment: doan hop le\n");

  traj_robot_t r = robot();
  traj_limits_t lim = limits();
  traj_segment_t seg;
  traj_pose_t pa = pose(250.0, -80.0, 150.0, 20.0);
  traj_pose_t pb = pose(250.0, 80.0, 120.0, 50.0);
  traj_check_t chk;

  CHECK(traj_segment_init(&seg, &pa, &pb, 4.0) == ESP_OK, "init");
  esp_err_t e = traj_check_segment(&r, &lim, &seg, NULL, &chk);
  CHECK(e == ESP_OK && chk.reason == TRAJ_OK, "reason=%s", traj_reason_str(chk.reason));
  CHECK(chk.n_samples > 100, "so mau %d", chk.n_samples);
  CHECK(chk.max_cart_step_mm <= 2.0 + 1e-9, "buoc Cartesian %g mm", chk.max_cart_step_mm);
  CHECK(chk.min_abs_sin_q2 > TRAJ_MIN_SIN_Q2, "sin q2 min %g", chk.min_abs_sin_q2);

  // Diem dau / cuoi cua pulse khop IK truc tiep
  int br = 0;
  robot_joint_state_t qa, qb;
  CHECK(traj_ik_follow(&r.ik, &pa, NULL, &br, &qa) == ESP_OK, "IK Pa");
  br = chk.branch;
  CHECK(traj_ik_follow(&r.ik, &pb, &qa, &br, &qb) == ESP_OK, "IK Pb");
  CHECK(NEAR(chk.q_end.q1, qb.q1, 1e-9) && NEAR(chk.q_end.q2, qb.q2, 1e-9), "q_end");

  double d[4];
  traj_hand_to_drive(&r, &qb, d);

  for (int a = 0; a < 4; a++) {
    CHECK(NEAR(chk.pulse_end[a], traj_drive_to_pulse(&r, a, d[a]), 1e-6), "pulse_end %d", a);
  }

  // Toc do dinh = max |pps| tren luoi MIN hon (doc lap voi luoi cua check)
  for (int a = 0; a < 4; a++) {
    double peak = 0.0;
    int brr = chk.branch;
    robot_joint_state_t sd = chk.q_start;

    for (int i = 0; i <= 2000; i++) {
      traj_joint_ref_t jj;
      CHECK(traj_joint_ref(&r, &seg, 4.0 * i / 2000.0, &sd, &brr, &jj) == ESP_OK, "ref");
      peak = fmax(peak, fabs(jj.pps[a]));
      sd = jj.q;
    }

    CHECK(NEAR(chk.peak_pps[a], peak, peak * 0.01 + 1.0), "peak truc %d: %g vs %g", a,
          chk.peak_pps[a], peak);
  }

  // Van toc truc tai t=0 va t=T bang 0 (qua traj_joint_ref)
  traj_joint_ref_t jr;
  br = chk.branch;
  CHECK(traj_joint_ref(&r, &seg, 0.0, &chk.q_start, &br, &jr) == ESP_OK, "ref(0)");
  for (int a = 0; a < 4; a++) {
    CHECK(jr.pps[a] == 0.0, "pps(0) truc %d", a);
  }
  CHECK(traj_joint_ref(&r, &seg, 4.0, &chk.q_end, &br, &jr) == ESP_OK, "ref(T)");
  for (int a = 0; a < 4; a++) {
    CHECK(jr.pps[a] == 0.0, "pps(T) truc %d", a);
    CHECK(NEAR(jr.pulse[a], chk.pulse_end[a], 1e-6), "pulse(T) truc %d", a);
  }
}

/* ---- 7. Van toc truc = dao ham so cua vi tri truc ---- */
static void test_joint_velocity_matches_derivative(void) {
  printf("[7] Van toc truc (qua IK) = dao ham so cua pulse theo thoi gian\n");

  traj_robot_t r = robot();
  traj_segment_t seg;
  traj_pose_t pa = pose(250.0, -80.0, 150.0, 20.0);
  traj_pose_t pb = pose(250.0, 80.0, 120.0, 50.0);
  double T = 4.0, h = 1e-4;

  CHECK(traj_segment_init(&seg, &pa, &pb, T) == ESP_OK, "init");

  double worst_rel = 0.0;
  int br = 0;
  robot_joint_state_t seed;
  traj_joint_ref_t j0;

  CHECK(traj_joint_ref(&r, &seg, 0.0, NULL, &br, &j0) == ESP_OK, "ref0");
  seed = j0.q;

  for (int i = 5; i < 100; i += 5) {
    double t = T * i / 100.0;
    traj_joint_ref_t c, p, m;
    int b1 = br, b2 = br, b3 = br;

    CHECK(traj_joint_ref(&r, &seg, t, &seed, &b1, &c) == ESP_OK, "ref c");
    CHECK(traj_joint_ref(&r, &seg, t + h, &c.q, &b2, &p) == ESP_OK, "ref p");
    CHECK(traj_joint_ref(&r, &seg, t - h, &c.q, &b3, &m) == ESP_OK, "ref m");

    for (int a = 0; a < 4; a++) {
      double num = (p.pulse[a] - m.pulse[a]) / (2 * h);
      double scale = fmax(1.0, fabs(num));
      worst_rel = fmax(worst_rel, fabs(num - c.pps[a]) / scale);
    }
  }

  CHECK(worst_rel < 1e-3, "sai lech tuong doi %g", worst_rel);
}

/* ---- 8. Duong khong hop le du 2 dau hop le ---- */
static void test_invalid_path_with_valid_ends(void) {
  printf("[8] Hai dau hop le nhung duong thang di qua vung cam\n");

  traj_robot_t r = robot();
  traj_limits_t lim = limits();
  traj_segment_t seg;
  traj_check_t chk;
  robot_joint_state_t q;
  int br;

  // (0, 300) -> (0, -300): moi dau voi toi duoc, nhung duong thang di qua goc
  // toa do (r = 0 < |l1 - l2| = 35) la vung ngoai tam voi
  traj_pose_t pa = pose(0.0, 300.0, 150.0, 0.0);
  traj_pose_t pb = pose(0.0, -300.0, 150.0, 0.0);

  br = 0;
  CHECK(traj_ik_follow(&r.ik, &pa, NULL, &br, &q) == ESP_OK, "dau 1 hop le");
  br = 0;
  CHECK(traj_ik_follow(&r.ik, &pb, NULL, &br, &q) == ESP_OK, "dau 2 hop le");

  CHECK(traj_segment_init(&seg, &pa, &pb, 6.0) == ESP_OK, "init");
  esp_err_t e = traj_check_segment(&r, &lim, &seg, NULL, &chk);
  CHECK(e != ESP_OK && chk.reason != TRAJ_OK, "phai tu choi");
  CHECK(chk.reason == TRAJ_ERR_PATH_IK || chk.reason == TRAJ_ERR_BRANCH ||
            chk.reason == TRAJ_ERR_SINGULAR || chk.reason == TRAJ_ERR_JUMP,
        "ly do %s", traj_reason_str(chk.reason));
  CHECK(chk.fail_u > 0.0 && chk.fail_u < 1.0, "vi tri loi u=%g (giua duong)", chk.fail_u);
  printf("    -> tu choi: %s tai u=%.3f\n", traj_reason_str(chk.reason), chk.fail_u);
}

/* ---- 9. Ky di, ra ngoai tam voi, pulse, toc do, gia toc ---- */
static void test_rejections(void) {
  printf("[9] Ky di / ngoai tam / toc do / gia toc / pulse\n");

  traj_robot_t r = robot();
  traj_limits_t lim = limits();
  traj_segment_t seg;
  traj_check_t chk;

  // Ky di: (300,0) -> (384.9,0) keo duoi q2 -> 0 (tam voi toi da l1+l2 = 385)
  traj_pose_t a = pose(300.0, 0.0, 150.0, 0.0), b = pose(384.9, 0.0, 150.0, 0.0);
  CHECK(traj_segment_init(&seg, &a, &b, 5.0) == ESP_OK, "init");
  esp_err_t e = traj_check_segment(&r, &lim, &seg, NULL, &chk);
  CHECK(e != ESP_OK && (chk.reason == TRAJ_ERR_SINGULAR || chk.reason == TRAJ_ERR_JUMP ||
                        chk.reason == TRAJ_ERR_SPEED),
        "ky di: %s", traj_reason_str(chk.reason));
  printf("    ky di -> %s\n", traj_reason_str(chk.reason));

  // Ngoai tam voi o diem cuoi
  b = pose(500.0, 0.0, 150.0, 0.0);
  CHECK(traj_segment_init(&seg, &a, &b, 5.0) == ESP_OK, "init");
  e = traj_check_segment(&r, &lim, &seg, NULL, &chk);
  // Toi bien tam voi (r -> 385) dao ham IK -> vo cung nen co the bi bat o toc do /
  // gia toc / ky di truoc khi toi diem ngoai tam: chi can tu choi giua duong
  CHECK(e != ESP_OK && chk.fail_u > 0.0 && chk.fail_u < 1.0, "ngoai tam: %s u=%g",
        traj_reason_str(chk.reason), chk.fail_u);
  printf("    ngoai tam -> %s tai u=%.3f\n", traj_reason_str(chk.reason), chk.fail_u);

  // Diem dau ngoai tam
  a = pose(600.0, 0.0, 150.0, 0.0);
  b = pose(250.0, 0.0, 150.0, 0.0);
  CHECK(traj_segment_init(&seg, &a, &b, 5.0) == ESP_OK, "init");
  e = traj_check_segment(&r, &lim, &seg, NULL, &chk);
  CHECK(e != ESP_OK && chk.reason == TRAJ_ERR_START_IK, "dau ngoai: %s", traj_reason_str(chk.reason));

  // Vuot gioi han khop q3: z qua cao (q3 = z - 274 + 76 + 47 = z - 151 > 0)
  a = pose(250.0, 0.0, 150.0, 0.0);
  b = pose(250.0, 0.0, 200.0, 0.0);
  CHECK(traj_segment_init(&seg, &a, &b, 5.0) == ESP_OK, "init");
  e = traj_check_segment(&r, &lim, &seg, NULL, &chk);
  CHECK(e != ESP_OK && chk.reason == TRAJ_ERR_PATH_IK, "vuot q3: %s", traj_reason_str(chk.reason));

  // Qua nhanh: T qua ngan
  a = pose(250.0, -100.0, 150.0, 0.0);
  b = pose(250.0, 100.0, 150.0, 90.0);
  CHECK(traj_segment_init(&seg, &a, &b, 0.05) == ESP_OK, "init T=50 ms");
  e = traj_check_segment(&r, &lim, &seg, NULL, &chk);
  CHECK(e != ESP_OK && (chk.reason == TRAJ_ERR_SPEED || chk.reason == TRAJ_ERR_ACCEL),
        "qua nhanh: %s", traj_reason_str(chk.reason));
  printf("    qua nhanh -> %s (truc %d)\n", traj_reason_str(chk.reason), chk.fail_axis);

  // Toc do driver thap hon -> tu choi, KHONG tu kep toc do
  traj_limits_t slow = lim;
  for (int i = 0; i < 4; i++) {
    slow.max_pps[i] = 20000.0;
  }
  CHECK(traj_segment_init(&seg, &a, &b, 3.0) == ESP_OK, "init");
  e = traj_check_segment(&r, &slow, &seg, NULL, &chk);
  CHECK(e != ESP_OK && chk.reason == TRAJ_ERR_SPEED, "Axis Max Speed thap: %s",
        traj_reason_str(chk.reason));

  // Gia toc driver thap (Acc Time dai)
  traj_limits_t lowacc = lim;
  for (int i = 0; i < 4; i++) {
    lowacc.acc_pps2[i] = 1000.0;
  }
  e = traj_check_segment(&r, &lowacc, &seg, NULL, &chk);
  CHECK(e != ESP_OK && chk.reason == TRAJ_ERR_ACCEL, "gia toc thap: %s",
        traj_reason_str(chk.reason));

  // Pulse vuot gioi han
  traj_limits_t smallp = lim;
  smallp.max_pulse = 1000.0;
  e = traj_check_segment(&r, &smallp, &seg, NULL, &chk);
  CHECK(e != ESP_OK && chk.reason == TRAJ_ERR_PULSE_RANGE, "pulse: %s",
        traj_reason_str(chk.reason));

  // Cau hinh sai
  traj_limits_t bad = lim;
  bad.max_pps[2] = 0.0;
  e = traj_check_segment(&r, &bad, &seg, NULL, &chk);
  CHECK(e != ESP_OK && chk.reason == TRAJ_ERR_INPUT, "cau hinh sai");
}

/* ---- 10. Truc dao chieu tren duong thang: chia chang don dieu ---- */
static void test_axis_reversal_stages(void) {
  printf("[10] Truc dao chieu: tach chang don dieu\n");

  traj_robot_t r = robot();
  traj_limits_t lim = limits();
  traj_segment_t seg;
  traj_check_t chk;

  // Duong tim duoc bang quet: (-300,180) -> (-120,240) lam servo2 va q4 dao chieu
  traj_pose_t a = pose(-300.0, 180.0, 150.0, 0.0);
  traj_pose_t b = pose(-120.0, 240.0, 150.0, 0.0);
  CHECK(traj_segment_init(&seg, &a, &b, 6.0) == ESP_OK, "init");
  esp_err_t e = traj_check_segment(&r, &lim, &seg, NULL, &chk);
  CHECK(e == ESP_OK, "hop le: %s", traj_reason_str(chk.reason));

  int reversing = 0;
  for (int ax = 0; ax < 4; ax++) {
    if (chk.stages[ax] > 1) {
      reversing++;
      printf("    truc %d: %d chang, cuc tri tai t=%.3f s, pulse=%.0f\n", ax,
             chk.stages[ax], chk.stage_end_t[ax][0], chk.stage_end_pulse[ax][0]);
      CHECK(chk.stage_end_t[ax][0] > 0.0 && chk.stage_end_t[ax][0] < seg.T, "t cuc tri");
      CHECK(NEAR(chk.stage_end_t[ax][chk.stages[ax] - 1], seg.T, 1e-9), "chang cuoi toi T");
      CHECK(NEAR(chk.stage_end_pulse[ax][chk.stages[ax] - 1], chk.pulse_end[ax], 1e-9),
            "chang cuoi toi pulse_end");
    }
  }

  CHECK(reversing >= 1, "phai co it nhat 1 truc dao chieu");

  // Moi chang don dieu: kiem tra tu mau
  // (o day chi kiem cac chang co dau xen ke nhau)
  for (int ax = 0; ax < 4; ax++) {
    double prev = chk.pulse_start[ax];
    int sgn = 0;

    for (int k = 0; k < chk.stages[ax]; k++) {
      double d = chk.stage_end_pulse[ax][k] - prev;

      if (fabs(d) >= 1.0) {
        int s = d > 0 ? 1 : -1;
        CHECK(sgn == 0 || s == -sgn, "chang %d truc %d khong xen ke dau", k, ax);
        sgn = s;
      }

      prev = chk.stage_end_pulse[ax][k];
    }
  }
}

/* ---- 11. Dao chieu qua nhieu lan / truc cham ---- */
static void test_slow_axis(void) {
  printf("[11] Truc dich chuyen rat nho: chay 1 lan, khong override\n");

  traj_robot_t r = robot();
  traj_limits_t lim = limits();
  traj_segment_t seg;
  traj_check_t chk;

  // Doi x co 0.5 mm: moi truc chi chay vai chuc pulse, dinh toc do < 62 pps
  traj_pose_t a = pose(250.0, 0.0, 150.0, 0.0);
  traj_pose_t b = pose(250.5, 0.0, 150.0, 0.0);
  CHECK(traj_segment_init(&seg, &a, &b, 4.0) == ESP_OK, "init");
  esp_err_t e = traj_check_segment(&r, &lim, &seg, NULL, &chk);
  CHECK(e == ESP_OK, "hop le: %s", traj_reason_str(chk.reason));

  int n_slow = 0;

  for (int ax = 0; ax < 4; ax++) {
    if (chk.moves[ax]) {
      CHECK(chk.slow[ax] == (chk.peak_pps[ax] < TRAJ_SLOW_AXIS_PPS),
            "truc %d: slow=%d nhung peak=%.1f pps", ax, chk.slow[ax], chk.peak_pps[ax]);
      n_slow += chk.slow[ax];
    }

    CHECK(chk.stages[ax] == 1, "truc cham / dung yen chi co 1 chang");
  }

  CHECK(n_slow >= 1, "phai co truc cham");

  // Truc dung yen (q3, z khong doi): khong chay
  CHECK(!chk.moves[2], "truc q3 (z khong doi) khong duoc chay");
  printf("    moves=%d%d%d%d slow=%d%d%d%d peak=%.1f/%.1f/%.1f/%.1f pps\n",
         chk.moves[0], chk.moves[1], chk.moves[2], chk.moves[3], chk.slow[0],
         chk.slow[1], chk.slow[2], chk.slow[3], chk.peak_pps[0], chk.peak_pps[1],
         chk.peak_pps[2], chk.peak_pps[3]);
}

/* ---- 12. Trinh tu 2 doan P0 -> P1 -> P2 ---- */
static void test_two_segment_sequence(void) {
  printf("[12] Trinh tu 2 doan: dieu kien noi tai P1\n");

  traj_robot_t r = robot();
  traj_limits_t lim = limits();
  traj_pose_t p0, p1 = pose(250.0, -60.0, 150.0, 10.0), p2 = pose(250.0, 100.0, 120.0, 40.0);
  robot_joint_state_t q0 = {10.0, 50.0, -10.0, 5.0};

  CHECK(traj_pose_from_joint(&r, &q0, &p0) == ESP_OK, "FK q0");

  traj_segment_t s1, s2;
  traj_check_t c1, c2;

  CHECK(traj_segment_init(&s1, &p0, &p1, 3.0) == ESP_OK, "init s1");
  CHECK(traj_segment_init(&s2, &p1, &p2, 4.0) == ESP_OK, "init s2");

  esp_err_t e1 = traj_check_segment(&r, &lim, &s1, &q0, &c1);
  CHECK(e1 == ESP_OK, "s1: %s", traj_reason_str(c1.reason));
  CHECK(NEAR(c1.q_start.q1, q0.q1, 1e-6) && NEAR(c1.q_start.q2, q0.q2, 1e-6),
        "doan 1 bat dau dung tai khop thuc");

  // Doan 2 bat dau tu khop cuoi doan 1, giu nhanh
  esp_err_t e2 = traj_check_segment(&r, &lim, &s2, &c1.q_end, &c2);
  CHECK(e2 == ESP_OK, "s2: %s", traj_reason_str(c2.reason));
  CHECK(c2.branch == c1.branch, "giu nhanh nghiem giua 2 doan");
  CHECK(NEAR(c2.q_start.q1, c1.q_end.q1, 1e-9) && NEAR(c2.q_start.q2, c1.q_end.q2, 1e-9) &&
            NEAR(c2.q_start.q3, c1.q_end.q3, 1e-9) && NEAR(c2.q_start.q4, c1.q_end.q4, 1e-9),
        "khop cuoi doan 1 == khop dau doan 2");

  for (int a = 0; a < 4; a++) {
    CHECK(NEAR(c1.pulse_end[a], c2.pulse_start[a], 1e-6), "pulse noi tiep truc %d", a);
  }

  // Van toc tham chieu = 0 tai noi 2 doan (P1)
  traj_joint_ref_t j1, j2;
  int br = c1.branch;
  CHECK(traj_joint_ref(&r, &s1, 3.0, &c1.q_end, &br, &j1) == ESP_OK, "ref s1(T)");
  br = c2.branch;
  CHECK(traj_joint_ref(&r, &s2, 0.0, &c2.q_start, &br, &j2) == ESP_OK, "ref s2(0)");
  for (int a = 0; a < 4; a++) {
    CHECK(j1.pps[a] == 0.0 && j2.pps[a] == 0.0, "pps tai P1 truc %d", a);
  }

  // Bo qua doan tiep can khi da o P1 (Pa == Pb): doan khong dai van hop le,
  // dung o noi se bi executor bo qua truoc khi goi check
  traj_segment_t s0;
  CHECK(traj_segment_init(&s0, &p1, &p1, 1.0) == ESP_OK, "doan khong dai hop le");
  traj_check_t c0;
  CHECK(traj_check_segment(&r, &lim, &s0, &c1.q_end, &c0) == ESP_OK, "check doan khong dai");
  CHECK(!c0.moves[0] && !c0.moves[1] && !c0.moves[2] && !c0.moves[3], "khong truc nao chay");
}

/* ---- 13. Thoat ky di (Home) bang noi suy quintic trong khong gian khop ---- */
static void test_joint_space_exit(void) {
  printf("[13] Thoat ky di (Home): doan khop quintic\n");

  traj_robot_t r = robot();
  traj_limits_t lim = limits();

  robot_joint_state_t home = {0.0, 0.0, 0.0, 0.0};
  traj_pose_t p1 = pose(300.0, -100.0, 151.0, 0.0);

  // (a) Cartesian tu Home van BI TU CHOI (khong tat kiem tra ky di)
  traj_pose_t ph;
  CHECK(traj_pose_from_joint(&r, &home, &ph) == ESP_OK, "FK home");
  traj_segment_t sc;
  traj_check_t cc;
  CHECK(traj_segment_init(&sc, &ph, &p1, 5.0) == ESP_OK, "init cart");
  CHECK(traj_check_segment(&r, &lim, &sc, &home, &cc) == ESP_FAIL &&
            cc.reason == TRAJ_ERR_SINGULAR,
        "Cartesian tu Home phai bi tu choi: reason=%d", cc.reason);

  // (b) Nghiem IK cua P1 (2 nhanh)
  robot_joint_state_t qb[2];
  int found = 0;
  for (int br = 1; br >= -1; br -= 2) {
    int b = br;
    if (traj_ik_follow(&r.ik, &p1, &home, &b, &qb[found]) == ESP_OK) {
      found++;
    }
  }
  CHECK(found == 2, "P1 co 2 nghiem: %d", found);

  // (c) Doan khop Home -> P1: hop le, dau ra dung, toc do dau / cuoi = 0
  for (int i = 0; i < found; i++) {
    traj_segment_t sj;
    traj_check_t cj;
    CHECK(traj_segment_init_joint(&sj, &r, &home, &qb[i], 5.0) == ESP_OK, "init joint %d", i);
    esp_err_t e = traj_check_segment(&r, &lim, &sj, &home, &cj);
    CHECK(e == ESP_OK && cj.reason == TRAJ_OK, "doan khop %d hop le: reason=%d u=%.3f", i,
          cj.reason, cj.fail_u);
    CHECK(NEAR(cj.q_end.q1, qb[i].q1, 1e-9) && NEAR(cj.q_end.q2, qb[i].q2, 1e-9) &&
              NEAR(cj.q_end.q4, qb[i].q4, 1e-9),
          "q_end = nghiem IK");

    // Cuoi doan cung Pose = P1
    traj_pose_t pe;
    traj_pose_from_joint(&r, &cj.q_end, &pe);
    CHECK(NEAR(pe.x, p1.x, 1e-6) && NEAR(pe.y, p1.y, 1e-6) && NEAR(pe.z, p1.z, 1e-6) &&
              NEAR(pe.phi, p1.phi, 1e-6),
          "FK(q_end) = P1");

    int br = 0;
    traj_joint_ref_t j0, jm, j1;
    CHECK(traj_joint_ref(&r, &sj, 0.0, &home, &br, &j0) == ESP_OK, "ref 0");
    CHECK(traj_joint_ref(&r, &sj, 2.5, &home, &br, &jm) == ESP_OK, "ref giua");
    CHECK(traj_joint_ref(&r, &sj, 5.0, &home, &br, &j1) == ESP_OK, "ref T");
    for (int a = 0; a < 4; a++) {
      CHECK(j0.pps[a] == 0.0 && j1.pps[a] == 0.0, "van toc dau/cuoi = 0, truc %d", a);
      // Tai giua: pulse = trung binh 2 dau (s = 0.5), van toc = 1.875 * delta / T
      CHECK(NEAR(jm.pulse[a], 0.5 * (j0.pulse[a] + j1.pulse[a]), 1e-6), "pulse giua truc %d", a);
      CHECK(NEAR(jm.pps[a], 1.875 * (j1.pulse[a] - j0.pulse[a]) / 5.0, 1e-6),
            "pps giua truc %d: %g", a, jm.pps[a]);
    }

    // Doan Cartesian P1 -> P2 noi tiep tu q_end phai hop le va CUNG nhanh
    traj_pose_t p2 = pose(260.0, -140.0, 111.0, 0.0);
    traj_segment_t s2;
    traj_check_t c2;
    CHECK(traj_segment_init(&s2, &p1, &p2, 10.0) == ESP_OK, "init P1->P2");
    CHECK(traj_check_segment(&r, &lim, &s2, &cj.q_end, &c2) == ESP_OK,
          "P1->P2 tu q_end: reason=%d", c2.reason);
    CHECK(c2.branch == ((qb[i].q2 >= 0.0) ? 1 : -1), "giu nhanh %d", c2.branch);
  }

  // (d) Dich doan khop cung o ky di -> TU CHOI (khong chi la dung yen)
  traj_pose_t pk = pose(385.0, 0.0, 151.0, 0.0);
  robot_joint_state_t qk = {10.0, 0.0, 0.0, -10.0};
  traj_segment_t sk;
  traj_check_t ck;
  (void)pk;
  CHECK(traj_segment_init_joint(&sk, &r, &home, &qk, 5.0) == ESP_OK, "init joint ky di");
  CHECK(traj_check_segment(&r, &lim, &sk, &home, &ck) == ESP_FAIL &&
            ck.reason == TRAJ_ERR_SINGULAR,
        "dich ky di bi tu choi: reason=%d", ck.reason);

  // (e) Doan khop di qua ky di GIUA duong (q2: +20 -> -20) -> TU CHOI
  robot_joint_state_t qa = {10.0, 20.0, 0.0, 0.0}, qz = {10.0, -20.0, 0.0, 0.0};
  CHECK(traj_segment_init_joint(&sk, &r, &qa, &qz, 5.0) == ESP_OK, "init qua ky di");
  CHECK(traj_check_segment(&r, &lim, &sk, &qa, &ck) == ESP_FAIL &&
            ck.reason == TRAJ_ERR_SINGULAR,
        "qua ky di giua duong bi tu choi: reason=%d u=%.3f", ck.reason, ck.fail_u);

  // (f) Doan khop vuot gioi han toc do -> bi tu choi nhu doan Cartesian
  traj_limits_t slow = lim;
  for (int a = 0; a < 4; a++) {
    slow.max_pps[a] = 1000.0;
  }
  CHECK(traj_segment_init_joint(&sk, &r, &home, &qb[0], 5.0) == ESP_OK, "init");
  CHECK(traj_check_segment(&r, &slow, &sk, &home, &ck) == ESP_FAIL &&
            ck.reason == TRAJ_ERR_SPEED,
        "toc do khop bi kiem: reason=%d", ck.reason);

  // (g) Du lieu xau
  robot_joint_state_t bad = {NAN, 0, 0, 0};
  CHECK(traj_segment_init_joint(&sk, &r, &home, &bad, 5.0) == ESP_ERR_INVALID_ARG, "NaN");
  CHECK(traj_segment_init_joint(&sk, &r, &home, &qb[0], 0.0) == ESP_ERR_INVALID_ARG, "T=0");
}

int main(void) {
  test_quintic_boundary();
  test_segment_line_and_derivatives();
  test_invalid_input();
  test_motor_conversion();
  test_fk_ik_consistency();
  test_check_valid_segment();
  test_joint_velocity_matches_derivative();
  test_invalid_path_with_valid_ends();
  test_rejections();
  test_axis_reversal_stages();
  test_slow_axis();
  test_two_segment_sequence();
  test_joint_space_exit();

  printf("\nKET QUA: %d dat, %d loi\n", s_pass, s_fail);
  return s_fail ? 1 : 0;
}
