/*
 * traj_cli: chay thu vien quy hoach quy dao (traj.c) tren may tinh, nhap tham
 * so giong MATLAB, in cac diem quy dao ra CSV de ve bang plot_traj.py.
 * Khong can ESP-IDF, khong can board.
 *
 * Che do:
 *   p2p  Trajectory_PointtoPoint(t, P0, Pf, V0, Vf, t0, tf): 1 chang P0 -> Pf
 *   seq  MultiPoint_Sequencer: Home + N diem, moi cap chia 3 chang
 *        (nang Z len z_safe -> di ngang -> ha Z)
 *
 * Chay khong doi so de duoc hoi tung tham so (Enter = giu gia tri mac dinh).
 * Chi tiet cac co: ./traj_cli --help
 *
 * CSV (stdout hoac --out): dong "# key=value" la thong tin phu, tiep theo la
 * bang: t,seg,stage,q1..q4,dq1..dq4,x,y,z,phi,vx,vy,vz,vphi
 *   goc: do, q3: mm, van toc: do/s, mm/s; (x,y,z) mm, phi do.
 */
#include "traj.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
  // chung
  robot_ik_config_t geom;
  double rmin, rmax, dt, margin;
  const char *out;
  // p2p
  robot_ik_target_t P0, Pf, V0, Vf;
  double t0, tf;
  // seq
  robot_ik_target_t home;
  double zsafe, tz, txy;
  robot_ik_target_t wp[TRAJ_SEQ_MAX_POINTS];
  int nwp;
} opts_t;

static traj_seq_t g_seq; // ~5.7 KB

static void defaults(opts_t *o) {
  memset(o, 0, sizeof(*o));
  o->geom = (robot_ik_config_t){.l0 = 274.0, .l1 = 210.0, .l2 = 175.0, .l3 = 47.0, .k = 76.0};
  o->rmin = TRAJ_DEFAULT_R_MIN_MM;
  o->rmax = TRAJ_DEFAULT_R_MAX_MM;
  o->dt = 0.01;
  o->margin = 0.0;
  o->P0 = (robot_ik_target_t){385.0, 0.0, 110.0, 0.0};
  o->Pf = (robot_ik_target_t){-128.0, 252.0, 50.0, 0.0};
  o->t0 = 0.0;
  o->tf = 5.0;
  o->home = (robot_ik_target_t){385.0, 0.0, 110.0, 0.0};
  o->zsafe = 110.0;
  o->tz = 1.5;
  o->txy = 5.0;
}

static void default_waypoints(opts_t *o) {
  static const robot_ik_target_t demo[4] = {{-128.0, 252.0, 50.0, 0.0},
                                            {0.0, -252.0, 50.0, 0.0},
                                            {0.0, -385.0, 10.0, 0.0},
                                            {385.0, 0.0, 110.0, 0.0}};
  for (int i = 0; i < 4; ++i)
    o->wp[i] = demo[i];
  o->nwp = 4;
}

static const char *err_name(esp_err_t e) {
  switch (e) {
  case ESP_OK: return "OK";
  case ESP_ERR_INVALID_ARG: return "INVALID_ARG (tham so sai, vd T <= 0)";
  case ESP_ERR_INVALID_STATE: return "INVALID_STATE";
  case ESP_ERR_NOT_FOUND: return "NOT_FOUND (ngoai vung lam viec / khong co nghiem IK / vuot gioi han khop)";
  case ESP_ERR_NO_MEM: return "NO_MEM (qua nhieu diem)";
  default: return "loi khac";
  }
}

// ---------------------------------------------------------------------------
// Doc tham so
// ---------------------------------------------------------------------------
static void usage(void) {
  fprintf(stderr,
          "Cach dung:\n"
          "  traj_cli                 (hoi tung tham so)\n"
          "  traj_cli p2p [--P0 x y z phi] [--Pf x y z phi] [--V0 x y z phi]\n"
          "               [--Vf x y z phi] [--t0 s] [--tf s]\n"
          "  traj_cli seq [--home x y z phi] [--zsafe mm] [--tz s] [--txy s]\n"
          "               [--wp x y z phi]...   (lap lai cho tung diem; khong co = chuoi demo)\n"
          "Chung: [--dt s] [--margin s] [--geom l0 l1 l2 l3 k] [--rmin mm] [--rmax mm]\n"
          "       [--out file.csv]\n"
          "Don vi: mm, do, giay. Mac dinh p2p: P0=(385,0,110,0) Pf=(-128,252,50,0) t0=0 tf=5.\n"
          "Luu y: V0, Vf duoc nhan nhung KHONG dung (van toc dau/cuoi luon = 0).\n");
}

static int read_n(int argc, char **argv, int *i, int n, double *v) {
  if (*i + n >= argc) {
    fprintf(stderr, "Thieu gia tri cho %s (can %d so)\n", argv[*i], n);
    return 0;
  }
  for (int k = 0; k < n; ++k) {
    char *e;
    v[k] = strtod(argv[*i + 1 + k], &e);
    if (e == argv[*i + 1 + k] || *e != '\0' || !isfinite(v[k])) {
      fprintf(stderr, "Gia tri khong hop le cho %s: '%s'\n", argv[*i], argv[*i + 1 + k]);
      return 0;
    }
  }
  *i += n;
  return 1;
}

static int parse_flags(int argc, char **argv, int start, opts_t *o) {
  double v[5];
  for (int i = start; i < argc; ++i) {
    const char *a = argv[i];
    if (!strcmp(a, "--P0") || !strcmp(a, "--Pf") || !strcmp(a, "--V0") ||
        !strcmp(a, "--Vf") || !strcmp(a, "--home") || !strcmp(a, "--wp")) {
      if (!read_n(argc, argv, &i, 4, v))
        return 0;
      robot_ik_target_t p = {v[0], v[1], v[2], v[3]};
      if (!strcmp(a, "--P0")) o->P0 = p;
      else if (!strcmp(a, "--Pf")) o->Pf = p;
      else if (!strcmp(a, "--V0")) o->V0 = p;
      else if (!strcmp(a, "--Vf")) o->Vf = p;
      else if (!strcmp(a, "--home")) o->home = p;
      else {
        if (o->nwp >= TRAJ_SEQ_MAX_POINTS - 1) {
          fprintf(stderr, "Qua nhieu --wp (toi da %d)\n", TRAJ_SEQ_MAX_POINTS - 1);
          return 0;
        }
        o->wp[o->nwp++] = p;
      }
    } else if (!strcmp(a, "--geom")) {
      if (!read_n(argc, argv, &i, 5, v))
        return 0;
      o->geom = (robot_ik_config_t){v[0], v[1], v[2], v[3], v[4]};
    } else if (!strcmp(a, "--t0") || !strcmp(a, "--tf") || !strcmp(a, "--dt") ||
               !strcmp(a, "--margin") || !strcmp(a, "--zsafe") ||
               !strcmp(a, "--tz") || !strcmp(a, "--txy") || !strcmp(a, "--rmin") ||
               !strcmp(a, "--rmax")) {
      if (!read_n(argc, argv, &i, 1, v))
        return 0;
      if (!strcmp(a, "--t0")) o->t0 = v[0];
      else if (!strcmp(a, "--tf")) o->tf = v[0];
      else if (!strcmp(a, "--dt")) o->dt = v[0];
      else if (!strcmp(a, "--margin")) o->margin = v[0];
      else if (!strcmp(a, "--zsafe")) o->zsafe = v[0];
      else if (!strcmp(a, "--tz")) o->tz = v[0];
      else if (!strcmp(a, "--txy")) o->txy = v[0];
      else if (!strcmp(a, "--rmin")) o->rmin = v[0];
      else o->rmax = v[0];
    } else if (!strcmp(a, "--out")) {
      if (i + 1 >= argc) {
        fprintf(stderr, "Thieu ten file cho --out\n");
        return 0;
      }
      o->out = argv[++i];
    } else {
      fprintf(stderr, "Khong biet co '%s'\n", a);
      return 0;
    }
  }
  return 1;
}

static double ask(const char *prompt, double def) {
  char buf[128];
  fprintf(stderr, "%s [%g]: ", prompt, def);
  if (!fgets(buf, sizeof(buf), stdin))
    return def;
  char *e;
  double v = strtod(buf, &e);
  return (e == buf || !isfinite(v)) ? def : v;
}

static void ask_target(const char *name, robot_ik_target_t *p) {
  fprintf(stderr, "%s:\n", name);
  p->x = ask("  x   (mm) ", p->x);
  p->y = ask("  y   (mm) ", p->y);
  p->z = ask("  z   (mm) ", p->z);
  p->phi = ask("  phi (do) ", p->phi);
}

static int interactive(opts_t *o, int *mode) {
  *mode = (int)ask("Che do: 1 = p2p (1 chang P0 -> Pf), 2 = seq (nhieu diem)", 1);
  if (*mode != 1 && *mode != 2) {
    fprintf(stderr, "Che do khong hop le\n");
    return 0;
  }
  if (*mode == 1) {
    ask_target("P0", &o->P0);
    ask_target("Pf", &o->Pf);
    ask_target("V0 (khong dung, luon = 0)", &o->V0);
    ask_target("Vf (khong dung, luon = 0)", &o->Vf);
    o->t0 = ask("t0 (s)", o->t0);
    o->tf = ask("tf (s)", o->tf);
  } else {
    ask_target("Home", &o->home);
    o->zsafe = ask("z_safe (mm)", o->zsafe);
    o->tz = ask("t_z  - thoi gian len/xuong Z (s)", o->tz);
    o->txy = ask("t_xy - thoi gian di ngang (s)", o->txy);
    default_waypoints(o);
    int n = (int)ask("So diem muc tieu", o->nwp);
    if (n < 1 || n > TRAJ_SEQ_MAX_POINTS - 1) {
      fprintf(stderr, "So diem phai trong [1, %d]\n", TRAJ_SEQ_MAX_POINTS - 1);
      return 0;
    }
    for (int i = o->nwp; i < n; ++i)
      o->wp[i] = o->wp[o->nwp - 1];
    o->nwp = n;
    for (int i = 0; i < n; ++i) {
      char name[32];
      snprintf(name, sizeof(name), "Diem %d", i + 1);
      ask_target(name, &o->wp[i]);
    }
  }
  o->dt = ask("Chu ky lay mau dt (s)", o->dt);
  o->margin = ask("Thoi gian giu them sau khi ket thuc (s)", o->margin);
  return 1;
}

// ---------------------------------------------------------------------------
// Xuat CSV + thong ke
// ---------------------------------------------------------------------------
typedef struct {
  int n;
  double dq_max[4];
  double vcart_max;
  double qmin[4], qmax[4];
} stats_t;

static void stats_init(stats_t *s) {
  memset(s, 0, sizeof(*s));
  for (int i = 0; i < 4; ++i) {
    s->qmin[i] = INFINITY;
    s->qmax[i] = -INFINITY;
  }
}

static void emit(FILE *f, stats_t *s, double t, int seg, int stage,
                 const traj_point_t *p) {
  fprintf(f,
          "%.6f,%d,%d,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,"
          "%.6f,%.6f,%.6f,%.6f\n",
          t, seg, stage, p->q_ref.q1, p->q_ref.q2, p->q_ref.q3, p->q_ref.q4,
          p->dq_ref.q1, p->dq_ref.q2, p->dq_ref.q3, p->dq_ref.q4, p->p_ref.x,
          p->p_ref.y, p->p_ref.z, p->p_ref.phi, p->v_ref.x, p->v_ref.y,
          p->v_ref.z, p->v_ref.phi);
  const double q[4] = {p->q_ref.q1, p->q_ref.q2, p->q_ref.q3, p->q_ref.q4};
  const double dq[4] = {p->dq_ref.q1, p->dq_ref.q2, p->dq_ref.q3, p->dq_ref.q4};
  for (int i = 0; i < 4; ++i) {
    s->dq_max[i] = fmax(s->dq_max[i], fabs(dq[i]));
    s->qmin[i] = fmin(s->qmin[i], q[i]);
    s->qmax[i] = fmax(s->qmax[i], q[i]);
  }
  s->vcart_max = fmax(s->vcart_max, sqrt(p->v_ref.x * p->v_ref.x + p->v_ref.y * p->v_ref.y +
                                         p->v_ref.z * p->v_ref.z));
  s->n++;
}

static void print_stats(const stats_t *s) {
  static const char *nm[4] = {"q1", "q2", "q3", "q4"};
  static const double lo[4] = {Q1_MIN, Q2_MIN, Q3_MIN, Q4_MIN};
  static const double hi[4] = {Q1_MAX, Q2_MAX, Q3_MAX, Q4_MAX};
  fprintf(stderr, "So diem: %d\n", s->n);
  for (int i = 0; i < 4; ++i) {
    fprintf(stderr, "  %s: [%9.3f, %9.3f]  (gioi han [%g, %g])  |van toc| max = %.3f %s\n",
            nm[i], s->qmin[i], s->qmax[i], lo[i], hi[i], s->dq_max[i],
            i == 2 ? "mm/s" : "do/s");
  }
  fprintf(stderr, "  van toc tinh tien dau cong tac (x,y,z) max = %.3f mm/s\n", s->vcart_max);
}

static void write_header(FILE *f, const opts_t *o, const char *mode) {
  fprintf(f, "# mode=%s\n", mode);
  fprintf(f, "# geom=%g %g %g %g %g\n", o->geom.l0, o->geom.l1, o->geom.l2,
          o->geom.l3, o->geom.k);
  fprintf(f, "# limits=%g %g %g %g %g %g %g %g\n", Q1_MIN, Q1_MAX, Q2_MIN,
          Q2_MAX, Q3_MIN, Q3_MAX, Q4_MIN, Q4_MAX);
  fprintf(f, "# rmin=%g\n# rmax=%g\n", o->rmin, o->rmax);
}

static void write_columns(FILE *f) {
  fprintf(f, "t,seg,stage,q1,q2,q3,q4,dq1,dq2,dq3,dq4,x,y,z,phi,vx,vy,vz,vphi\n");
}

static int sample_count(double span, double dt) { return (int)floor(span / dt + 1e-9); }

// ---------------------------------------------------------------------------
static int run_p2p(const opts_t *o, FILE *f) {
  traj_config_t cfg;
  traj_config_init(&cfg, &o->geom);
  cfg.r_min = o->rmin;
  cfg.r_max = o->rmax;
  traj_p2p_state_t st;
  traj_p2p_state_init(&st);

  if (fabs(o->V0.x) + fabs(o->V0.y) + fabs(o->V0.z) + fabs(o->V0.phi) +
          fabs(o->Vf.x) + fabs(o->Vf.y) + fabs(o->Vf.z) + fabs(o->Vf.phi) >
      0.0) {
    fprintf(stderr, "Chu y: V0/Vf khac 0 nhung bi BO QUA (van toc dau/cuoi luon = 0).\n");
  }

  write_header(f, o, "p2p");
  fprintf(f, "# P0=%g %g %g %g\n# Pf=%g %g %g %g\n# t0=%g\n# tf=%g\n", o->P0.x,
          o->P0.y, o->P0.z, o->P0.phi, o->Pf.x, o->Pf.y, o->Pf.z, o->Pf.phi,
          o->t0, o->tf);
  write_columns(f);

  double span = (o->tf - o->t0) + o->margin;
  int n = sample_count(span, o->dt);
  int extra = (n * o->dt < span - 1e-9); // them mau cuoi dung tai moc ket thuc
  int total = n + 1 + extra;
  stats_t s;
  stats_init(&s);
  for (int i = 0; i < total; ++i) {
    double t = (extra && i == total - 1) ? o->t0 + span : o->t0 + i * o->dt;
    traj_point_t p;
    esp_err_t err = traj_p2p_step(&cfg, &st, t, &o->P0, &o->Pf, &o->V0, &o->Vf,
                                  o->t0, o->tf, NULL, &p);
    if (err != ESP_OK) {
      fprintf(stderr, "LOI: traj_p2p_step -> %s\n", err_name(err));
      return 1;
    }
    emit(f, &s, t, 0, -1, &p);
  }
  fprintf(stderr, "Ke hoach: %s\n", st.plan.use_mid ? "co diem trung gian q2 = 0" : "noi suy truc tiep q_start -> q_end");
  print_stats(&s);
  return 0;
}

static int run_seq(const opts_t *o, FILE *f) {
  traj_config_t cfg;
  traj_config_init(&cfg, &o->geom);
  cfg.r_min = o->rmin;
  cfg.r_max = o->rmax;

  esp_err_t err = traj_seq_init(&g_seq, &cfg, &o->home, o->zsafe, o->tz, o->txy);
  if (err != ESP_OK) {
    fprintf(stderr, "LOI: traj_seq_init -> %s\n", err_name(err));
    return 1;
  }
  for (int i = 0; i < o->nwp; ++i) {
    err = traj_seq_add_point(&g_seq, &o->wp[i]);
    if (err != ESP_OK) {
      fprintf(stderr, "LOI: them diem %d -> %s\n", i + 1, err_name(err));
      return 1;
    }
  }
  err = traj_seq_plan(&g_seq, NULL);
  if (err != ESP_OK) {
    int idx = g_seq.fail_index;
    static const char *sn[3] = {"nang Z", "di ngang", "ha Z"};
    fprintf(stderr, "LOI: traj_seq_plan -> %s\n", err_name(err));
    if (idx >= 0)
      fprintf(stderr, "  tai chang %d (cap diem %d -> %d, %s)\n", idx, idx / 3,
              idx / 3 + 1, sn[idx % 3]);
    return 1;
  }

  write_header(f, o, "seq");
  fprintf(f, "# zsafe=%g\n# tz=%g\n# txy=%g\n# total_T=%g\n", o->zsafe, o->tz,
          o->txy, g_seq.total_T);
  for (int i = 0; i < g_seq.num_pts; ++i) {
    fprintf(f, "# point%d=%g %g %g %g\n", i, g_seq.points[i].x,
            g_seq.points[i].y, g_seq.points[i].z, g_seq.points[i].phi);
  }
  write_columns(f);

  double span = g_seq.total_T + o->margin;
  int n = sample_count(span, o->dt);
  int extra = (n * o->dt < span - 1e-9);
  int total = n + 1 + extra;
  stats_t s;
  stats_init(&s);
  for (int i = 0; i < total; ++i) {
    double t = (extra && i == total - 1) ? span : i * o->dt;
    traj_point_t p;
    traj_stage_t st;
    err = traj_seq_eval(&g_seq, t, &p, NULL);
    if (err == ESP_OK)
      err = traj_seq_stage_at(&g_seq, t, &st);
    if (err != ESP_OK) {
      fprintf(stderr, "LOI: traj_seq_eval(t=%.3f) -> %s\n", t, err_name(err));
      return 1;
    }
    emit(f, &s, t, st.segment, st.stage, &p);
  }
  fprintf(stderr, "Tong thoi gian: %.3f s (%d cap diem, %d chang)\n", g_seq.total_T,
          g_seq.num_pts - 1, 3 * (g_seq.num_pts - 1));
  print_stats(&s);
  return 0;
}

int main(int argc, char **argv) {
  opts_t o;
  defaults(&o);
  int mode = 0; // 1 = p2p, 2 = seq

  if (argc >= 2 && (!strcmp(argv[1], "--help") || !strcmp(argv[1], "-h"))) {
    usage();
    return 0;
  }

  int flag_start = 1;
  if (argc >= 2 && argv[1][0] != '-') {
    if (!strcmp(argv[1], "p2p")) mode = 1;
    else if (!strcmp(argv[1], "seq")) mode = 2;
    else {
      fprintf(stderr, "Che do '%s' khong hop le (p2p | seq)\n", argv[1]);
      usage();
      return 2;
    }
    flag_start = 2;
    if (!parse_flags(argc, argv, flag_start, &o)) {
      usage();
      return 2;
    }
    if (mode == 2 && o.nwp == 0)
      default_waypoints(&o);
  } else if (argc == 1 || (argc >= 2 && !strcmp(argv[1], "--out"))) {
    if (argc >= 2 && !parse_flags(argc, argv, 1, &o)) {
      usage();
      return 2;
    }
    if (!interactive(&o, &mode))
      return 2;
  } else {
    usage();
    return 2;
  }

  if (!isfinite(o.dt) || o.dt <= 1e-6 || o.margin < 0.0) {
    fprintf(stderr, "dt phai > 1e-6 va margin >= 0\n");
    return 2;
  }

  FILE *f = stdout;
  if (o.out) {
    f = fopen(o.out, "w");
    if (!f) {
      perror(o.out);
      return 2;
    }
  }
  int rc = (mode == 1) ? run_p2p(&o, f) : run_seq(&o, f);
  if (f != stdout)
    fclose(f);
  if (rc == 0 && o.out)
    fprintf(stderr, "Da ghi %s\n", o.out);
  return rc;
}
