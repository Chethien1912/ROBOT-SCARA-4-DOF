/* ============================================================================
 * traj_exec.c - CHAY QUY DAO BAC 5 (CARTESIAN) TREN 4 SERVO
 *
 * MUC LUC
 *   [1] INCLUDE + TRANG THAI CHUNG
 *   [2] KIEM TRA TRUOC KHI CHAY (doc driver, vi tri bat dau, kiem tra 2 doan)
 *   [3] CHAY 1 DOAN (chu ky 0x53 + 0x3A, chang don dieu, xac nhan toi dich)
 *   [4] TASK + STATE MACHINE
 *   [5] API (start / cancel / status)
 *   [6] LENH TEXT Q
 *
 * STATE MACHINE:
 *   IDLE -> APPROACH_P1 -> MOVE_P1_P2 -> DONE
 *             (bo qua neu da o P1)
 *   Moi trang thai dang chay co the sang STOPPED (S / X) hoac ERROR (loi bus,
 *   alarm, limit, bam sai, tre chu ky, khong toi dich).
 *   DONE chi khi CA HAI: het thoi gian tham chieu VA vi tri thuc (0x53) toi
 * dich trong TRAJ_ARRIVE_TOL, motor khong con MOTIONING (0x40).
 * ============================================================================
 */

#include <math.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "ezservo_protocol.h"
#include "json_api.h"
#include "robot_ctrl.h"
#include "robot_ik.h"
#include "traj_exec.h"

static const char *TAG = "traj_exec";

/* ============================================================================
 * [1] TRANG THAI CHUNG
 * ============================================================================
 */

// So tham so driver (manual Text, bang parameter)
#define PARAM_AXIS_MAX_SPEED 1
#define PARAM_AXIS_ACC_TIME 3
#define PARAM_AXIS_DEC_TIME 4

#define TRAJ_STAGE_TOL 0.05    // [do / mm] coi la da toi cuc tri cua chang
#define TRAJ_STATUS_EVERY 4    // doc 0x40 moi N chu ky
#define TRAJ_OVERRUN_FAIL 5    // so chu ky tre LIEN TIEP thi dung
#define TRAJ_RESTART_MAX 3     // so lan khoi dong lai chang khi motor khong chay / dung truoc dich
#define TRAJ_HOLD_MAX_FRAC 0.15 // cho STARTING toi da 15% thoi gian doan
#define TRAJ_LOG_SAMPLES 400   // so mau toi da trong nhat ky (giam mau theo do dai lan chay)
#define TRAJ_EVENT_MAX 40      // so su kien chan doan toi da / lan chay
#define TRAJ_EVENT_PRINT 10    // so su kien in tu dong khi ket thuc
#define TRAJ_START_LIMIT_TOL                                                   \
  1.0 // vi tri bat dau duoc lech gioi han khop toi nay

typedef struct {
  traj_request_t req;
  traj_limits_t lim;
  traj_segment_t seg[2];
  traj_check_t chk[2];
  bool run[2];
  robot_joint_state_t q_meas; // hand, tu 0x53 luc bat dau
  uint32_t period_ms;
  uint32_t acc_ms[TRAJ_AXES]; // Axis Acc Time (parameter 3) cua tung driver
  uint32_t dec_ms[TRAJ_AXES]; // Axis Dec Time (parameter 4)
  bool joint_approach;        // doan 0 la noi suy khop (thoat ky di)
} plan_t;

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static traj_status_t s_status; // bao ve boi s_mux
static plan_t s_plan;          // chi dung khi s_busy
static volatile bool s_busy;   // dang kiem tra truoc / dang chay
static volatile bool s_cancel;
static volatile bool s_cancel_emg;

// Ly do that bai cua task (chi task ghi)
static char s_fail_reason[16];
static char s_fail_detail[120];

static const char *state_names[] = {"idle", "approach_p1", "move_p1_p2",
                                    "done", "stopped",     "error"};

const char *traj_exec_state_name(traj_state_t state) {
  return ((unsigned)state < sizeof(state_names) / sizeof(state_names[0]))
             ? state_names[state]
             : "?";
}

/* ---- Nhat ky chan doan (RAM, khong in trong luc chay de khong lam tre RS485) ---- */
typedef enum { EV_REFUSE = 0, EV_NOT_MOVING, EV_RESTART } ev_kind_t;

typedef struct {
  uint8_t kind, id, seg, resp; // resp = communication status that (vd 0x85)
  bool flags_ok;
  uint16_t count; // so lan lien tiep
  uint32_t flags; // status 0x40
  uint32_t t_ms, T_ms;
  int32_t act, ref, target, ref_pps, cmd_pps;
} ev_t;

typedef struct {
  uint8_t seg;
  uint32_t t_ms; // ms tu dau doan
  int32_t ref[TRAJ_AXES], act[TRAJ_AXES], cmd[TRAJ_AXES];
  float cart_mm;
} smp_t;

static ev_t s_ev[TRAJ_EVENT_MAX];
static int s_ev_n;
static uint32_t s_ev_lost;
static smp_t s_log[TRAJ_LOG_SAMPLES];
static int s_log_n;
static uint32_t s_log_every = 1;
static uint32_t s_log_cycle;
static bool s_log_valid; // co nhat ky cua lan chay truoc

typedef struct {
  int seg;
  double t, T;
  int32_t act, target;
  double ref, ref_pps, cmd_pps;
  uint32_t flags;
  bool flags_ok;
  uint8_t resp;
  int count;
} evctx_t;

static void ev_add(ev_kind_t kind, uint8_t id, const evctx_t *c) {
  if (s_ev_n >= TRAJ_EVENT_MAX) {
    s_ev_lost++;
    return;
  }

  ev_t *e = &s_ev[s_ev_n++];

  e->kind = (uint8_t)kind;
  e->id = id;
  e->seg = (uint8_t)c->seg;
  e->resp = c->resp;
  e->flags_ok = c->flags_ok;
  e->count = (uint16_t)c->count;
  e->flags = c->flags;
  e->t_ms = (uint32_t)(c->t * 1000.0);
  e->T_ms = (uint32_t)(c->T * 1000.0);
  e->act = c->act;
  e->ref = (int32_t)lround(c->ref);
  e->target = c->target;
  e->ref_pps = (int32_t)lround(c->ref_pps);
  e->cmd_pps = (int32_t)lround(c->cmd_pps);
}

static void set_fail(const char *reason, const char *fmt, ...) {
  strlcpy(s_fail_reason, reason, sizeof(s_fail_reason));

  va_list ap;
  va_start(ap, fmt);
  vsnprintf(s_fail_detail, sizeof(s_fail_detail), fmt, ap);
  va_end(ap);
}

static void info_fail(traj_plan_info_t *info, const char *reason,
                      const char *fmt, ...) {
  strlcpy(info->reason, reason, sizeof(info->reason));

  va_list ap;
  va_start(ap, fmt);
  vsnprintf(info->detail, sizeof(info->detail), fmt, ap);
  va_end(ap);
}

static const char *reason_code(traj_reason_t r) {
  switch (r) {
  case TRAJ_OK:
    return "ok";
  case TRAJ_ERR_INPUT:
    return "bad_input";
  case TRAJ_ERR_START_IK:
    return "ik_start";
  case TRAJ_ERR_PATH_IK:
    return "ik_path";
  case TRAJ_ERR_BRANCH:
    return "branch";
  case TRAJ_ERR_JUMP:
    return "jump";
  case TRAJ_ERR_SINGULAR:
    return "singular";
  case TRAJ_ERR_PULSE_RANGE:
    return "pulse_range";
  case TRAJ_ERR_SPEED:
    return "speed";
  case TRAJ_ERR_ACCEL:
    return "accel";
  case TRAJ_ERR_REVERSALS:
    return "reversals";
  default:
    return "reject";
  }
}

static void status_reset(const plan_t *p) {
  portENTER_CRITICAL(&s_mux);
  memset(&s_status, 0, sizeof(s_status));
  s_status.state = TRAJ_ST_IDLE;
  s_status.segment = -1;
  s_status.approach_skipped = !p->run[0];
  s_status.period_ms = p->period_ms;
  portEXIT_CRITICAL(&s_mux);
}

static void status_state(traj_state_t st, int segment, double T) {
  portENTER_CRITICAL(&s_mux);
  s_status.state = st;
  s_status.segment = segment;
  s_status.seg_T = T;
  s_status.seg_time = 0.0;
  portEXIT_CRITICAL(&s_mux);
}

static void status_progress(double seg_time, double progress, uint32_t cycles,
                            uint32_t overruns, double late_ms) {
  portENTER_CRITICAL(&s_mux);
  s_status.seg_time = seg_time;
  s_status.progress = progress;
  s_status.cycles += cycles;
  s_status.overruns = overruns;

  if (late_ms > s_status.max_late_ms) {
    s_status.max_late_ms = late_ms;
  }

  portEXIT_CRITICAL(&s_mux);
}

static void status_track(int axis, double err_units) {
  portENTER_CRITICAL(&s_mux);

  if (err_units > s_status.max_track[axis]) {
    s_status.max_track[axis] = err_units;
  }

  portEXIT_CRITICAL(&s_mux);
}

static void status_cart(double mm, double deg) {
  portENTER_CRITICAL(&s_mux);

  if (mm > s_status.max_cart_mm) {
    s_status.max_cart_mm = mm;
  }

  if (deg > s_status.max_cart_deg) {
    s_status.max_cart_deg = deg;
  }

  portEXIT_CRITICAL(&s_mux);
}

static void status_count(bool refusal) {
  portENTER_CRITICAL(&s_mux);

  if (refusal) {
    s_status.refusals++;
  } else {
    s_status.restarts++;
  }

  portEXIT_CRITICAL(&s_mux);
}

/* ============================================================================
 * [2] KIEM TRA TRUOC KHI CHAY
 * ============================================================================
 */

static bool all_finite(const double *v, int n) {
  for (int i = 0; i < n; i++) {
    if (!isfinite(v[i])) {
      return false;
    }
  }

  return true;
}

static bool joint_within(const robot_joint_state_t *q, double tol) {
  return q->q1 >= Q1_MIN - tol && q->q1 <= Q1_MAX + tol &&
         q->q2 >= Q2_MIN - tol && q->q2 <= Q2_MAX + tol &&
         q->q3 >= Q3_MIN - tol && q->q3 <= Q3_MAX + tol &&
         q->q4 >= Q4_MIN - tol && q->q4 <= Q4_MAX + tol;
}

// Doc vi tri thuc 4 truc [pulse]; loi -> ESP error, ghi info neu co
static esp_err_t read_actual(int32_t act[TRAJ_AXES], uint32_t timeout_ms,
                             traj_plan_info_t *info) {
  for (int a = 0; a < TRAJ_AXES; a++) {
    esp_err_t err = ezservo_get_actual_pos(s_servo_ids[a], &act[a], timeout_ms);

    if (err != ESP_OK) {
      if (info != NULL) {
        info_fail(info, "bus", "ID %u: doc vi tri thuc (0x53) loi: %s",
                  s_servo_ids[a], esp_err_to_name(err));
      }

      return err;
    }
  }

  return ESP_OK;
}

// pulse thuc -> khop hand (cung quy uoc voi quy dao)
static void actual_to_hand(const int32_t act[TRAJ_AXES],
                           robot_joint_state_t *hand) {
  const traj_robot_t *r = robot_traj_config();
  double drive[TRAJ_AXES];

  for (int a = 0; a < TRAJ_AXES; a++) {
    drive[a] = traj_pulse_to_drive(r, a, (double)act[a]);
  }

  traj_drive_to_hand(r, drive, hand);
}

/*
 * read_drivers: moi truc doc 0x40 (phai SERVO ON, khong alarm / E-stop /
 * limit / dang chay), parameter 1 / 3 / 4 (gioi han that cua driver), 0x53.
 */
static esp_err_t read_drivers(plan_t *p, traj_plan_info_t *info,
                              int32_t act[TRAJ_AXES]) {
  for (int a = 0; a < TRAJ_AXES; a++) {
    uint8_t id = s_servo_ids[a];
    uint32_t st = 0;
    esp_err_t err = ezservo_get_axis_status(id, &st, SERVO_TIMEOUT_MS);

    if (err != ESP_OK) {
      info_fail(info, "bus", "ID %u: doc status (0x40) loi: %s", id,
                esp_err_to_name(err));
      return err;
    }

    if (st & EZSERVO_FLAG_ERROR_ALL) {
      info_fail(info, "alarm", "ID %u dang co alarm (status 0x%08lX)", id,
                (unsigned long)st);
      return ESP_ERR_INVALID_STATE;
    }

    if (st & EZSERVO_FLAG_EMG_STOP) {
      info_fail(info, "emergency", "ID %u dang E-Stop", id);
      return ESP_ERR_INVALID_STATE;
    }

    if (!(st & EZSERVO_FLAG_SERVO_ON)) {
      info_fail(info, "servo_off", "ID %u chua Servo ON", id);
      return ESP_ERR_INVALID_STATE;
    }

    if (st & EZSERVO_FLAG_MOTIONING) {
      info_fail(info, "moving", "ID %u dang chay, doi dung roi chay quy dao",
                id);
      return ESP_ERR_INVALID_STATE;
    }

    if (st & (EZSERVO_FLAG_HW_POS_LIMIT | EZSERVO_FLAG_HW_NEG_LIMIT)) {
      info_fail(info, "limit", "ID %u dang cham limit (status 0x%08lX)", id,
                (unsigned long)st);
      return ESP_ERR_INVALID_STATE;
    }

    int32_t vmax = 0, tacc = 0, tdec = 0;

    if ((err = ezservo_get_parameter(id, PARAM_AXIS_MAX_SPEED, &vmax,
                                     SERVO_TIMEOUT_MS)) != ESP_OK ||
        (err = ezservo_get_parameter(id, PARAM_AXIS_ACC_TIME, &tacc,
                                     SERVO_TIMEOUT_MS)) != ESP_OK ||
        (err = ezservo_get_parameter(id, PARAM_AXIS_DEC_TIME, &tdec,
                                     SERVO_TIMEOUT_MS)) != ESP_OK) {
      info_fail(info, "bus", "ID %u: doc parameter 1/3/4 loi: %s", id,
                esp_err_to_name(err));
      return err;
    }

    if (vmax < 1 || tacc < 1 || tdec < 1) {
      info_fail(info, "bad_param",
                "ID %u: parameter khong hop le (max speed %ld, acc %ld ms, "
                "dec %ld ms)",
                id, (long)vmax, (long)tacc, (long)tdec);
      return ESP_ERR_INVALID_RESPONSE;
    }

    // Gia toc toi da = Axis Max Speed / thoi gian tang (giam) toc cham hon
    double t_ms = (tacc > tdec) ? tacc : tdec;

    p->lim.max_pps[a] = (double)vmax;
    p->lim.acc_pps2[a] = (double)vmax / (t_ms / 1000.0);
    p->acc_ms[a] = (uint32_t)tacc;
    p->dec_ms[a] = (uint32_t)tdec;
    info->drv_max_pps[a] = (double)vmax;
    info->drv_acc_ms[a] = (uint32_t)tacc;
    info->drv_dec_ms[a] = (uint32_t)tdec;
  }

  p->lim.max_pulse = ROBOT_MAX_PULSE;

  return read_actual(act, SERVO_TIMEOUT_MS, info);
}

/*
 * measure_bus: doc 4 truc (0x53) vai lan, tra thoi gian 1 vong [ms].
 * 1 chu ky chay = 1 vong 0x53 + 1 vong 0x3A + 1 / TRAJ_STATUS_EVERY vong 0x40,
 * cac giao dich co cung kich thuoc khung nen lay ~2.25 vong.
 */
static esp_err_t measure_bus(double *round_ms, traj_plan_info_t *info) {
  const int rounds = 3;
  int32_t act[TRAJ_AXES];
  int64_t t0 = esp_timer_get_time();

  for (int i = 0; i < rounds; i++) {
    esp_err_t err = read_actual(act, SERVO_TIMEOUT_MS, info);

    if (err != ESP_OK) {
      return err;
    }
  }

  *round_ms = (double)(esp_timer_get_time() - t0) / 1000.0 / rounds;
  return ESP_OK;
}

static void fill_info_segment(traj_plan_info_t *info, int si,
                              const traj_check_t *chk) {
  info->seg_valid[si] = true;

  for (int a = 0; a < TRAJ_AXES; a++) {
    info->peak_pps[si][a] = chk->peak_pps[a];
    info->peak_acc[si][a] = chk->peak_acc[a];
    info->stages[si][a] = chk->stages[a];
  }
}

/*
 * suggest_T: doan bi tu choi vi toc do / gia toc -> thu tang T (x1.5, toi da 8
 * lan) tim T nho nhat dat kiem tra. CHI GOI Y: T cua nguoi dung KHONG bi doi.
 * Khong goi y khi nguyen nhan khac (ngoai tam, gioi han khop, ky di...).
 */
static double suggest_T(const plan_t *p, int si,
                        const robot_joint_state_t *seed) {
  traj_segment_t s = p->seg[si];
  traj_check_t c;
  double T = s.T;

  for (int i = 0; i < 8; i++) {
    T *= 1.5;

    if (T > TRAJ_T_MAX_S) {
      return 0.0;
    }

    s.T = T;

    if (traj_check_segment(robot_traj_config(), &p->lim, &s, seed, &c) ==
        ESP_OK) {
      return T;
    }

    if (c.reason != TRAJ_ERR_SPEED && c.reason != TRAJ_ERR_ACCEL) {
      return 0.0;
    }
  }

  return 0.0;
}

static void info_reject(plan_t *p, int si, const char *name,
                        const robot_joint_state_t *seed, traj_plan_info_t *info) {
  const traj_check_t *c = &p->chk[si];

  info_fail(info, reason_code(c->reason), "doan %s: %s (u=%.3f, truc %d)", name,
            traj_reason_str(c->reason), c->fail_u, c->fail_axis + 1);

  if (c->reason == TRAJ_ERR_SPEED || c->reason == TRAJ_ERR_ACCEL) {
    double Ts = suggest_T(p, si, seed);

    info->suggest_T[si] = Ts;

    size_t n = strlen(info->detail);

    if (Ts > 0.0) {
      snprintf(info->detail + n, sizeof(info->detail) - n,
               "; T=%.2f s cua ban KHONG doi, thu T >= %.1f s", p->seg[si].T,
               Ts);
    } else {
      snprintf(info->detail + n, sizeof(info->detail) - n,
               "; khong tim duoc T <= %.0f s dat kiem tra", TRAJ_T_MAX_S);
    }
  }
}

static esp_err_t check_one(plan_t *p, int si, const traj_pose_t *pa,
                           const traj_pose_t *pb, double T,
                           const robot_joint_state_t *seed,
                           traj_plan_info_t *info) {
  const char *name = (si == 0) ? "hien tai->P1" : "P1->P2";

  if (traj_segment_init(&p->seg[si], pa, pb, T) != ESP_OK) {
    info_fail(info, "bad_input", "doan %s: T khong hop le (0 < T <= %.0f s)",
              name, TRAJ_T_MAX_S);
    return ESP_ERR_INVALID_ARG;
  }

  esp_err_t err = traj_check_segment(robot_traj_config(), &p->lim, &p->seg[si],
                                     seed, &p->chk[si]);

  if (err != ESP_OK) {
    info_reject(p, si, name, seed, info);
    return ESP_FAIL;
  }

  fill_info_segment(info, si, &p->chk[si]);
  return ESP_OK;
}

/*
 * plan_joint_approach: robot dang o (hoac rat gan) DIEM KY DI (vd Home, q2 ~ 0)
 * nen duong thang Cartesian hien tai -> P1 khong the tinh (IK mat on dinh).
 * Thay bang noi suy quintic trong KHONG GIAN KHOP den chinh nghiem IK cua P1
 * (khong can nghich Jacobian nen khong ky di), roi doan P1 -> P2 Cartesian
 * binh thuong tu cau hinh do. Thu ca 2 nhanh IK cua P1, uu tien nhanh co
 * tong goc khop thay doi nho hon; chon nhanh dau tien ma CA 2 doan deu dat.
 * Kiem tra ky di KHONG bi tat: doan khop chi duoc o ky di o dau doan va phai
 * ket thuc o cau hinh khong ky di (traj_check_segment); doan Cartesian van
 * cam ky di o moi mau ke ca u = 0.
 */
static esp_err_t plan_joint_approach(plan_t *p, const traj_pose_t *p1,
                                     const traj_pose_t *p2,
                                     const traj_request_t *req,
                                     traj_plan_info_t *info) {
  const traj_robot_t *r = robot_traj_config();
  robot_joint_state_t cand[2];
  int n = 0;

  for (int br = 1; br >= -1; br -= 2) {
    int b = br;

    if (n < 2 && traj_ik_follow(&r->ik, p1, &p->q_meas, &b, &cand[n]) == ESP_OK) {
      n++;
    }
  }

  if (n == 0) {
    info_fail(info, "ik_start",
              "doan hien tai->P1 (thoat ky di): P1 khong co nghiem IK trong "
              "gioi han khop");
    return ESP_FAIL;
  }

  double d0 = fabs(cand[0].q1 - p->q_meas.q1) + fabs(cand[0].q2 - p->q_meas.q2) +
              fabs(cand[0].q3 - p->q_meas.q3) + fabs(cand[0].q4 - p->q_meas.q4);

  if (n == 2) {
    double d1 = fabs(cand[1].q1 - p->q_meas.q1) +
                fabs(cand[1].q2 - p->q_meas.q2) +
                fabs(cand[1].q3 - p->q_meas.q3) +
                fabs(cand[1].q4 - p->q_meas.q4);

    if (d1 < d0 - 1e-9) {
      robot_joint_state_t tmp = cand[0];
      cand[0] = cand[1];
      cand[1] = tmp;
    }
  }

  traj_plan_info_t first = *info;
  bool have_first = false;

  for (int i = 0; i < n; i++) {
    traj_plan_info_t t = *info;
    esp_err_t err;

    if (traj_segment_init_joint(&p->seg[0], r, &p->q_meas, &cand[i], req->t1) !=
        ESP_OK) {
      info_fail(&t, "bad_input", "doan khop: T1 / khop khong hop le");
      err = ESP_ERR_INVALID_ARG;
    } else {
      err = traj_check_segment(r, &p->lim, &p->seg[0], &p->q_meas, &p->chk[0]);

      if (err != ESP_OK) {
        info_reject(p, 0, "hien tai->P1 (khop, thoat ky di)", &p->q_meas, &t);
      } else {
        fill_info_segment(&t, 0, &p->chk[0]);
        err = check_one(p, 1, p1, p2, req->t2, &p->chk[0].q_end, &t);
      }
    }

    if (err == ESP_OK) {
      *info = t;
      info->approach_joint = true;
      p->joint_approach = true;
      return ESP_OK;
    }

    if (!have_first) {
      first = t;
      have_first = true;
    }
  }

  *info = first;
  return ESP_FAIL;
}

/*
 * plan_build: dung ke hoach + kiem tra toan bo. Tra loi qua info.
 * Khong gui lenh chay nao.
 */
static esp_err_t plan_build(const traj_request_t *req, plan_t *p,
                            traj_plan_info_t *info) {
  memset(p, 0, sizeof(*p));
  memset(info, 0, sizeof(*info));
  strlcpy(info->reason, "ok", sizeof(info->reason));
  p->req = *req;

  // --- 1. Du lieu nhap ---
  if (!all_finite(req->p1, 4) || !all_finite(req->p2, 4)) {
    info_fail(info, "bad_input", "P1, P2 phai la so huu han (khong NaN / Inf)");
    return ESP_ERR_INVALID_ARG;
  }

  if (!isfinite(req->t1) || req->t1 <= 0.0 || req->t1 > TRAJ_T_MAX_S) {
    info_fail(info, "bad_input",
              "T1 = %.3f khong hop le: can 0 < T1 <= %.0f s (T1 la thoi gian "
              "hien tai -> P1, khong dat 0)",
              req->t1, TRAJ_T_MAX_S);
    return ESP_ERR_INVALID_ARG;
  }

  if (!isfinite(req->t2) || req->t2 <= 0.0 || req->t2 > TRAJ_T_MAX_S) {
    info_fail(info, "bad_input", "T2 = %.3f khong hop le: can 0 < T2 <= %.0f s",
              req->t2, TRAJ_T_MAX_S);
    return ESP_ERR_INVALID_ARG;
  }

  // --- 2. Dieu kien robot ---
  for (int i = 0; i < SERVO_COUNT; i++) {
    if (robot_is_homing(s_servo_ids[i])) {
      info_fail(info, "homing", "ID %u dang tim Home", s_servo_ids[i]);
      return ESP_ERR_INVALID_STATE;
    }
  }

  // --- 3. Driver: status, parameter, vi tri thuc ---
  int32_t act[TRAJ_AXES];
  esp_err_t err = read_drivers(p, info, act);

  if (err != ESP_OK) {
    return err;
  }

  // --- 4. Vi tri bat dau: tu 0x53, KHONG dung s_joint (chi la lenh cu) ---
  const traj_robot_t *r = robot_traj_config();
  traj_pose_t cur;

  actual_to_hand(act, &p->q_meas);

  if (!joint_within(&p->q_meas, TRAJ_START_LIMIT_TOL)) {
    info_fail(info, "start_limit",
              "vi tri thuc ngoai gioi han khop: q1=%.2f q2=%.2f q3=%.2f "
              "q4=%.2f",
              p->q_meas.q1, p->q_meas.q2, p->q_meas.q3, p->q_meas.q4);
    return ESP_FAIL;
  }

  if (traj_pose_from_joint(r, &p->q_meas, &cur) != ESP_OK) {
    info_fail(info, "ik_start", "khong tinh duoc FK tu vi tri thuc");
    return ESP_FAIL;
  }

  info->start_pose[0] = cur.x;
  info->start_pose[1] = cur.y;
  info->start_pose[2] = cur.z;
  info->start_pose[3] = cur.phi;

  traj_pose_t p1 = {req->p1[0], req->p1[1], req->p1[2], req->p1[3]};
  traj_pose_t p2 = {req->p2[0], req->p2[1], req->p2[2], req->p2[3]};

  double dist =
      sqrt((cur.x - p1.x) * (cur.x - p1.x) + (cur.y - p1.y) * (cur.y - p1.y) +
           (cur.z - p1.z) * (cur.z - p1.z));

  p->run[0] =
      !(dist <= TRAJ_ARRIVE_TOL && fabs(cur.phi - p1.phi) <= TRAJ_ARRIVE_TOL);
  p->run[1] = true;
  info->approach_skipped = !p->run[0];

  // --- 5. Chu ky tu thoi gian giao dich RS485 do duoc ---
  double round_ms = 0.0;

  err = measure_bus(&round_ms, info);

  if (err != ESP_OK) {
    return err;
  }

  info->bus_round_ms = round_ms;

  double cycle_ms = round_ms * (2.0 + 1.0 / TRAJ_STATUS_EVERY);
  uint32_t period = (uint32_t)ceil(cycle_ms * 1.3 / 10.0) * 10; // boi so tick

  if (period < TRAJ_PERIOD_MIN_MS) {
    period = TRAJ_PERIOD_MIN_MS;
  }

  info->period_ms = period;
  p->period_ms = period;

  if (period > TRAJ_PERIOD_MAX_MS) {
    info_fail(info, "bus_slow",
              "1 vong doc 4 truc mat %.1f ms -> chu ky %lu ms > %d ms",
              round_ms, (unsigned long)period, TRAJ_PERIOD_MAX_MS);
    return ESP_FAIL;
  }

  double min_T = (double)TRAJ_MIN_CYCLES * period / 1000.0;

  if ((p->run[0] && req->t1 < min_T) || req->t2 < min_T) {
    info_fail(info, "too_short",
              "T qua ngan so voi chu ky bus (%lu ms): can T >= %.2f s "
              "(>= %d chu ky / doan)",
              (unsigned long)period, min_T, TRAJ_MIN_CYCLES);
    return ESP_FAIL;
  }

  // --- 6. Kiem tra TOAN DUONG ca 2 doan ---
  const robot_joint_state_t *seed = &p->q_meas;

  if (p->run[0] &&
      fabs(sin(p->q_meas.q2 * 3.14159265358979323846 / 180.0)) <
          TRAJ_MIN_SIN_Q2) {
    // Dang o ky di (Home...): thoat bang noi suy khop roi moi chay Cartesian
    return plan_joint_approach(p, &p1, &p2, req, info);
  }

  if (p->run[0]) {
    err = check_one(p, 0, &cur, &p1, req->t1, seed, info);

    if (err != ESP_OK) {
      return err;
    }

    seed = &p->chk[0].q_end;
  } else {
    // Van validate T1 de dau vao nhat quan
    traj_segment_t tmp;

    if (traj_segment_init(&tmp, &p1, &p1, req->t1) != ESP_OK) {
      info_fail(info, "bad_input", "T1 khong hop le");
      return ESP_ERR_INVALID_ARG;
    }
  }

  return check_one(p, 1, &p1, &p2, req->t2, seed, info);
}

/* ============================================================================
 * [3] CHAY 1 DOAN
 * ============================================================================
 */

typedef enum { SEG_OK = 0, SEG_CANCEL, SEG_FAIL } seg_rc_t;

/*
 * Trang thai LOGIC cua 1 truc trong 1 chang (suy ra tu phan hoi lenh + 0x40 +
 * vi tri; driver KHONG cung cap day du cac bit nay):
 *   IDLE      truc khong chay trong doan
 *   STARTING  vua gui 0x34 / khoi dong lai: CHUA gui 0x3A (driver co the dang
 *             tang toc len toc do 0x34, manual khong noi 0x3A co duoc nhan luc nay)
 *   RUNNING   da het thoi gian cho VA 0x40 xac nhan MOTIONING: gui 0x3A moi chu ky
 *   ARRIVED   toi cuc tri chang cuoi: ngung gui 0x3A
 * Loi (FAULT) khong luu o day: bao bang set_fail + return SEG_FAIL.
 */
typedef enum { AXS_IDLE = 0, AXS_STARTING, AXS_RUNNING, AXS_ARRIVED } axs_t;

typedef struct {
  bool moves;
  bool slow;
  axs_t st;
  int stage;
  int nstage;
  int dir;           // chieu cua chang hien tai (+1 / -1)
  int bus_fail;      // loi bus lien tiep
  int refuse;        // 0x3A bi driver tu choi lien tiep
  int restarts;      // so lan khoi dong lai chang
  int32_t last_act;  // vi tri thuc doc gan nhat
  int64_t t_cmd_us;  // luc gui 0x34 gan nhat
  int64_t hold_us;   // thoi gian cho truoc khi gui 0x3A
} axrt_t;


static int stage_dir(const traj_check_t *c, int a, int k) {
  double start = (k == 0) ? c->pulse_start[a] : c->stage_end_pulse[a][k - 1];
  return (c->stage_end_pulse[a][k] >= start) ? 1 : -1;
}

static void stop_all(bool emergency) {
  for (int a = 0; a < TRAJ_AXES; a++) {
    for (int attempt = 0; attempt < 2; attempt++) {
      esp_err_t err =
          emergency ? ezservo_emergency_stop(s_servo_ids[a], SERVO_TIMEOUT_MS)
                    : ezservo_move_stop(s_servo_ids[a], SERVO_TIMEOUT_MS);

      if (err == ESP_OK) {
        break;
      }

      ESP_LOGW(TAG, "ID %u: lenh dung loi %s (lan %d)", s_servo_ids[a],
               esp_err_to_name(err), attempt + 1);
    }
  }
}

// Kiem tra co 0x40 cua 1 truc; tra true neu on
static bool check_flags(uint8_t id, uint32_t st, bool *limit) {
  *limit = false;

  if (st & EZSERVO_FLAG_ERROR_ALL) {
    set_fail("alarm", "ID %u bao alarm (status 0x%08lX)", id,
             (unsigned long)st);
    return false;
  }

  if (st & EZSERVO_FLAG_EMG_STOP) {
    set_fail("emergency", "ID %u dang E-Stop", id);
    return false;
  }

  if (!(st & EZSERVO_FLAG_SERVO_ON)) {
    set_fail("servo_off", "ID %u mat Servo ON", id);
    return false;
  }

  if (st & (EZSERVO_FLAG_HW_POS_LIMIT | EZSERVO_FLAG_HW_NEG_LIMIT)) {
    set_fail("limit", "ID %u cham limit (status 0x%08lX)", id,
             (unsigned long)st);
    *limit = true;
    return false;
  }

  return true;
}

// Xu ly ket qua 1 giao dich trong vong chay: tra true neu phai dung chay
static bool bus_result(axrt_t *ax, esp_err_t err, uint8_t id,
                       const char *what) {
  if (err == ESP_OK) {
    ax->bus_fail = 0;
    return false;
  }

  if (err == ESP_FAIL) {
    return false; // driver tu choi: xu ly rieng boi ham goi
  }

  if (++ax->bus_fail >= TRAJ_BUS_FAIL_MAX) {
    set_fail("bus", "ID %u: %s loi %s (%d lan lien tiep)", id, what,
             esp_err_to_name(err), ax->bus_fail);
    return true;
  }

  return false;
}

static bool g_limit_fail; // lan chay hien tai dung do limit (stop khan cap)

// Vua gui 0x34 (bat dau / doi chang / khoi dong lai): doi truoc khi override
static void axis_started(const plan_t *p, axrt_t *ax, int a, double T) {
  double hold_ms = (double)p->acc_ms[a] + (double)p->period_ms;
  double cap = T * 1000.0 * TRAJ_HOLD_MAX_FRAC;

  if (hold_ms > cap) {
    hold_ms = cap;
  }

  ax->st = ax->slow ? AXS_RUNNING : AXS_STARTING;
  ax->t_cmd_us = esp_timer_get_time();
  ax->hold_us = (int64_t)(hold_ms * 1000.0);
  ax->refuse = 0;
}

static int refuse_limit(const plan_t *p, int a) {
  // Cho phep ~ (Acc + Dec) cua driver de ket thuc 1 lan tang / giam toc
  int n = (int)ceil((double)(p->acc_ms[a] + p->dec_ms[a]) /
                    (double)p->period_ms) +
          3;

  return (n < 5) ? 5 : n;
}

/*
 * Motor KHONG chay (0x40 khong MOTIONING) ma chua toi dich: khoi dong lai chang
 * bang 0x34 toi target, toi da TRAJ_RESTART_MAX lan. true = phai dung chay.
 */
static bool axis_restart(const plan_t *p, axrt_t *ax, int a, evctx_t *c,
                         uint32_t speed) {
  uint8_t id = s_servo_ids[a];

  ev_add(EV_NOT_MOVING, id, c);

  if (++ax->restarts > TRAJ_RESTART_MAX) {
    set_fail("driver",
             "ID %u: motor khong chay / dung truoc dich, da khoi dong lai %d "
             "lan (status 0x%08lX, thuc %ld, dich %ld)",
             id, ax->restarts - 1, (unsigned long)c->flags, (long)c->act,
             (long)c->target);
    return true;
  }

  status_count(false);

  esp_err_t e = ezservo_move_abs_pos(id, c->target, speed, TRAJ_BUS_TIMEOUT_MS);

  if (e == ESP_OK) {
    c->resp = 0;
    ev_add(EV_RESTART, id, c);
    axis_started(p, ax, a, c->T);
    return false;
  }

  if (e == ESP_FAIL) {
    return false; // 0x34 bi tu choi (motor dang dung?): thu lai chu ky sau
  }

  return bus_result(ax, e, id, "khoi dong lai 0x34");
}

static seg_rc_t run_segment(int si) {
  const plan_t *p = &s_plan;
  const traj_robot_t *r = robot_traj_config();
  const traj_segment_t *seg = &p->seg[si];
  const traj_check_t *chk = &p->chk[si];
  const double T = seg->T;
  const int64_t period_us = (int64_t)p->period_ms * 1000;

  double total_T = 0.0;
  double done_T = 0.0;

  for (int i = 0; i < 2; i++) {
    if (p->run[i]) {
      total_T += p->seg[i].T;

      if (i < si) {
        done_T += p->seg[i].T;
      }
    }
  }

  axrt_t ax[TRAJ_AXES];
  memset(ax, 0, sizeof(ax));

  // ---- Bat dau: 0x34 toi cuoi chang 0 voi toc do toi thieu (hoac trung binh
  //      neu truc cham). Cac lenh sau do chi doi toc do (0x3A). ----
  for (int a = 0; a < TRAJ_AXES; a++) {
    ax[a].moves = chk->moves[a];
    ax[a].slow = chk->slow[a];
    ax[a].nstage = chk->stages[a];
    ax[a].last_act = (int32_t)lround(chk->pulse_start[a]);
    ax[a].st = AXS_IDLE;

    if (!ax[a].moves) {
      continue;
    }

    double target = chk->stage_end_pulse[a][0];
    uint32_t speed = (uint32_t)TRAJ_OVERRIDE_MIN_PPS;

    if (ax[a].slow) {
      long avg = lround(fabs(target - chk->pulse_start[a]) / T);
      speed = (uint32_t)((avg < 1) ? 1 : avg);
    }

    ax[a].dir = stage_dir(chk, a, 0);

    esp_err_t err = ezservo_move_abs_pos(
        s_servo_ids[a], (int32_t)lround(target), speed, SERVO_TIMEOUT_MS);

    if (err != ESP_OK) {
      set_fail((err == ESP_FAIL) ? "driver" : "bus",
               "ID %u: lenh 0x34 bat dau doan that bai: %s", s_servo_ids[a],
               esp_err_to_name(err));
      return SEG_FAIL;
    }

    axis_started(p, &ax[a], a, T);
  }

  robot_joint_state_t prev_q = chk->q_start;
  int branch = chk->branch;
  int64_t t0 = esp_timer_get_time();
  int64_t cycle = 0;
  uint32_t overruns = 0;
  int consecutive_overrun = 0;

  // ---- Vong chu ky theo thoi gian THUC ----
  while (true) {
    if (s_cancel) {
      return SEG_CANCEL;
    }

    int64_t now = esp_timer_get_time();
    double t = (double)(now - t0) * 1e-6;

    if (t >= T) {
      break;
    }

    traj_joint_ref_t ref;

    esp_err_t err = traj_joint_ref(r, seg, t, &prev_q, &branch, &ref);

    if (err != ESP_OK) {
      set_fail("ik_path", "IK that bai giua duong tai t=%.3f s: %s", t,
               esp_err_to_name(err));
      return SEG_FAIL;
    }

    prev_q = ref.q;

    int32_t cmd_pps[TRAJ_AXES] = {0, 0, 0, 0};
    bool all_fresh = true; // moi truc chay deu doc 0x53 thanh cong chu ky nay

    for (int a = 0; a < TRAJ_AXES; a++) {
      if (!ax[a].moves || ax[a].slow) {
        continue;
      }

      if (s_cancel) {
        return SEG_CANCEL;
      }

      uint8_t id = s_servo_ids[a];
      int32_t act;

      err = ezservo_get_actual_pos(id, &act, TRAJ_BUS_TIMEOUT_MS);

      if (err != ESP_OK) {
        all_fresh = false;

        if (bus_result(&ax[a], err, id, "doc vi tri 0x53")) {
          return SEG_FAIL;
        }

        continue;
      }

      ax[a].bus_fail = 0;
      ax[a].last_act = act;

      // Sai so bam [do / mm tai truc ra]
      double track =
          fabs(traj_pulse_to_drive(r, a, (double)act - ref.pulse[a]));

      status_track(a, track);

      if (track > TRAJ_TRACK_ABORT) {
        set_fail("tracking",
                 "ID %u bam sai %.2f (> %.1f do/mm) tai t=%.2f s: ref %.0f, "
                 "thuc %ld pulse",
                 id, track, TRAJ_TRACK_ABORT, t, ref.pulse[a], (long)act);
        return SEG_FAIL;
      }

      // --- Chuyen chang don dieu khi truc dao chieu ---
      double stol = fabs(traj_drive_to_pulse(r, a, TRAJ_STAGE_TOL));
      int k = ax[a].stage;
      int32_t target_k = (int32_t)lround(chk->stage_end_pulse[a][k]);
      bool reached = labs((long)act - (long)target_k) <= (long)ceil(stol);

      if (reached) {
        if (k < ax[a].nstage - 1) {
          if (t >= chk->stage_end_t[a][k]) {
            int32_t nt = (int32_t)lround(chk->stage_end_pulse[a][k + 1]);

            err = ezservo_move_abs_pos(id, nt, (uint32_t)TRAJ_OVERRIDE_MIN_PPS,
                                       TRAJ_BUS_TIMEOUT_MS);

            if (err == ESP_OK) {
              ax[a].stage = k + 1;
              ax[a].dir = stage_dir(chk, a, k + 1);
              axis_started(p, &ax[a], a, T);
            } else if (err == ESP_FAIL) {
              // Motor co the con dang giam toc: thu lai chu ky sau
              if (++ax[a].refuse >= refuse_limit(p, a)) {
                set_fail("driver",
                         "ID %u: khong bat dau duoc chang %d (0x34 bi tu choi "
                         "%d lan, phan hoi 0x%02X)",
                         id, k + 2, ax[a].refuse, ezservo_last_status());
                return SEG_FAIL;
              }
            } else if (bus_result(&ax[a], err, id, "lenh 0x34 doi chang")) {
              return SEG_FAIL;
            }
          }
        } else {
          ax[a].st = AXS_ARRIVED; // toi cuc tri chang cuoi: ngung override
        }

        continue; // da toi cuc tri / dich cua chang: khong override
      }

      if (ax[a].st == AXS_ARRIVED) {
        ax[a].st = AXS_RUNNING; // bi day ra xa dich: tiep tuc dieu khien
      }

      // --- Toc do theo tham chieu + bu sai so (0x3A) ---
      double lag = (double)ax[a].dir * (ref.pulse[a] - (double)act);
      double ref_v = (double)ax[a].dir * ref.pps[a];
      double v = ref_v + TRAJ_FEEDBACK_KP * lag;

      if (v < TRAJ_OVERRIDE_MIN_PPS) {
        v = TRAJ_OVERRIDE_MIN_PPS;
      }

      if (v > p->lim.max_pps[a]) {
        v = p->lim.max_pps[a];
      }

      evctx_t ec = {.seg = si,
                    .t = t,
                    .T = T,
                    .act = act,
                    .target = target_k,
                    .ref = ref.pulse[a],
                    .ref_pps = ref_v,
                    .cmd_pps = v,
                    .flags = 0,
                    .flags_ok = false,
                    .resp = 0,
                    .count = 0};

      /*
       * STARTING: vua gui 0x34, driver co the dang tang toc. KHONG gui 0x3A
       * trong thoi gian cho (= Axis Acc Time + 1 chu ky, toi da 15% T). Het
       * thoi gian cho thi phai co 0x40 xac nhan MOTIONING moi override.
       */
      if (ax[a].st == AXS_STARTING) {
        if ((esp_timer_get_time() - ax[a].t_cmd_us) < ax[a].hold_us) {
          continue;
        }

        uint32_t s0 = 0;
        bool limit;

        err = ezservo_get_axis_status(id, &s0, TRAJ_BUS_TIMEOUT_MS);

        if (err != ESP_OK) {
          if (bus_result(&ax[a], err, id, "doc status 0x40")) {
            return SEG_FAIL;
          }

          continue;
        }

        if (!check_flags(id, s0, &limit)) {
          g_limit_fail = limit;
          return SEG_FAIL;
        }

        if (!(s0 & EZSERVO_FLAG_MOTIONING)) {
          ec.flags = s0;
          ec.flags_ok = true;

          if (axis_restart(p, &ax[a], a, &ec, (uint32_t)TRAJ_OVERRIDE_MIN_PPS)) {
            return SEG_FAIL;
          }

          continue;
        }

        ax[a].st = AXS_RUNNING;
      }

      err = ezservo_velocity_override(id, (uint32_t)lround(v),
                                      TRAJ_BUS_TIMEOUT_MS);

      if (err == ESP_FAIL) {
        /*
         * Driver tu choi 0x3A (0x85 = "running command failure": motor dang
         * chay / dang dung / servo OFF...). Manual KHONG noi ro dieu kien nao.
         * Doc 0x40 de phan loai:
         *   - alarm / E-stop / servo OFF / limit: dung ngay;
         *   - khong MOTIONING, chua toi dich: motor da dung -> khoi dong lai
         *     chang bang 0x34 (toi da TRAJ_RESTART_MAX lan);
         *   - van MOTIONING: tam thoi (driver dang tang / giam toc), thu lai
         *     chu ky sau; chi dung khi bi tu choi lien tiep qua
         *     ~(Acc + Dec Time) cua driver.
         * Chi ghi nhat ky (RAM), khong in trong luc chay.
         */
        ax[a].refuse++;
        status_count(true);

        ec.resp = ezservo_last_status();
        ec.count = ax[a].refuse;

        uint32_t st2 = 0;
        esp_err_t e2 = ezservo_get_axis_status(id, &st2, TRAJ_BUS_TIMEOUT_MS);
        bool known = (e2 == ESP_OK);

        ec.flags = st2;
        ec.flags_ok = known;
        ev_add(EV_REFUSE, id, &ec);

        if (known) {
          bool limit;

          if (!check_flags(id, st2, &limit)) {
            g_limit_fail = limit;
            return SEG_FAIL;
          }
        }

        bool moving = known && (st2 & EZSERVO_FLAG_MOTIONING);

        if (known && !moving) {
          if (axis_restart(p, &ax[a], a, &ec, (uint32_t)TRAJ_OVERRIDE_MIN_PPS)) {
            return SEG_FAIL;
          }
        } else if (ax[a].refuse >= refuse_limit(p, a)) {
          set_fail("driver",
                   "ID %u: 0x3A bi tu choi %d lan lien tiep (phan hoi 0x%02X) "
                   "du motor van MOTIONING (status 0x%08lX, thuc %ld, ref "
                   "%.0f, dich %ld)",
                   id, ax[a].refuse, ec.resp, (unsigned long)st2, (long)act,
                   ref.pulse[a], (long)target_k);
          return SEG_FAIL;
        }
      } else if (err == ESP_OK) {
        ax[a].refuse = 0;
        ax[a].bus_fail = 0;
        cmd_pps[a] = (int32_t)lround(v);
      } else if (bus_result(&ax[a], err, id, "lenh 0x3A")) {
        return SEG_FAIL;
      }
    }

    // --- Sai so Cartesian: FK(encoder) so voi FK(tham chieu) cung chu ky ---
    {
      int32_t a_all[TRAJ_AXES];
      robot_joint_state_t qa;
      traj_pose_t pa, pr;

      for (int a = 0; a < TRAJ_AXES; a++) {
        // Truc cham / khong chay khong duoc doc moi chu ky: lay theo tham chieu
        a_all[a] = (ax[a].moves && !ax[a].slow) ? ax[a].last_act
                                                : (int32_t)lround(ref.pulse[a]);
      }

      actual_to_hand(a_all, &qa);

      if (traj_pose_from_joint(r, &qa, &pa) == ESP_OK &&
          traj_pose_from_joint(r, &ref.q, &pr) == ESP_OK) {
        double e_mm = sqrt((pa.x - pr.x) * (pa.x - pr.x) +
                           (pa.y - pr.y) * (pa.y - pr.y) +
                           (pa.z - pr.z) * (pa.z - pr.z));
        double e_deg = fabs(pa.phi - pr.phi);

        status_cart(e_mm, e_deg);

        if (s_log_n < TRAJ_LOG_SAMPLES && (s_log_cycle % s_log_every) == 0) {
          smp_t *m = &s_log[s_log_n++];

          m->seg = (uint8_t)si;
          m->t_ms = (uint32_t)(t * 1000.0);
          m->cart_mm = (float)e_mm;

          for (int a = 0; a < TRAJ_AXES; a++) {
            m->ref[a] = (int32_t)lround(ref.pulse[a]);
            m->act[a] = a_all[a];
            m->cmd[a] = cmd_pps[a];
          }
        }

        s_log_cycle++;

        // Du lieu cu (doc loi chu ky nay) khong du de ket luan lech Cartesian
        if (all_fresh &&
            (e_mm > TRAJ_CART_ABORT_MM || e_deg > TRAJ_CART_ABORT_DEG)) {
          set_fail("tracking",
                   "sai so Cartesian %.1f mm / %.1f do (> %.0f mm / %.0f do) "
                   "tai t=%.2f s",
                   e_mm, e_deg, TRAJ_CART_ABORT_MM, TRAJ_CART_ABORT_DEG, t);
          return SEG_FAIL;
        }
      }
    }

    // --- Alarm / limit / servo ON: doc 0x40 theo chu ky, KHONG poll rieng ---
    if (cycle % TRAJ_STATUS_EVERY == 0) {
      for (int a = 0; a < TRAJ_AXES; a++) {
        uint32_t st;
        bool limit;

        err = ezservo_get_axis_status(s_servo_ids[a], &st, TRAJ_BUS_TIMEOUT_MS);

        if (err != ESP_OK) {
          if (bus_result(&ax[a], err, s_servo_ids[a], "doc status 0x40")) {
            return SEG_FAIL;
          }

          continue;
        }

        if (!check_flags(s_servo_ids[a], st, &limit)) {
          g_limit_fail = limit;
          return SEG_FAIL;
        }

        // Motor dung giua duong (RUNNING ma khong MOTIONING, chua toi dich)
        if (ax[a].st == AXS_RUNNING && !ax[a].slow && ax[a].moves &&
            !(st & EZSERVO_FLAG_MOTIONING) &&
            (esp_timer_get_time() - ax[a].t_cmd_us) >= ax[a].hold_us) {
          int k = ax[a].stage;
          int32_t target_k = (int32_t)lround(chk->stage_end_pulse[a][k]);
          long tol = (long)ceil(fabs(traj_drive_to_pulse(r, a, TRAJ_STAGE_TOL))) + 2;

          if (labs((long)ax[a].last_act - (long)target_k) > tol) {
            evctx_t ec = {.seg = si,
                          .t = t,
                          .T = T,
                          .act = ax[a].last_act,
                          .target = target_k,
                          .ref = ref.pulse[a],
                          .ref_pps = (double)ax[a].dir * ref.pps[a],
                          .cmd_pps = 0.0,
                          .flags = st,
                          .flags_ok = true,
                          .resp = 0,
                          .count = ax[a].refuse};

            if (axis_restart(p, &ax[a], a, &ec,
                             (uint32_t)TRAJ_OVERRIDE_MIN_PPS)) {
              return SEG_FAIL;
            }
          }
        }
      }
    }

    // --- Phat hien tre chu ky va canh cua so cho chu ky ke ---
    cycle++;

    int64_t target = t0 + cycle * period_us;
    int64_t after = esp_timer_get_time();
    double late_ms = 0.0;

    if (after > target) {
      // Xu ly lau hon 1 chu ky: dem tre, bo cac moc da qua
      overruns++;
      consecutive_overrun++;
      late_ms = (double)(after - target) / 1000.0;

      cycle += (after - target) / period_us + 1;
      target = t0 + cycle * period_us;

      if (consecutive_overrun >= TRAJ_OVERRUN_FAIL) {
        set_fail("overrun",
                 "%d chu ky lien tiep xu ly lau hon %lu ms (tre %.1f ms): bus "
                 "RS485 qua cham",
                 consecutive_overrun, (unsigned long)p->period_ms, late_ms);
        return SEG_FAIL;
      }
    } else {
      consecutive_overrun = 0;
    }

    double te = (double)(esp_timer_get_time() - t0) * 1e-6;

    status_progress(te < T ? te : T, (done_T + (te < T ? te : T)) / total_T, 1,
                    overruns, late_ms);

    int64_t wait_us = target - esp_timer_get_time();

    if (wait_us > 0) {
      TickType_t ticks = (TickType_t)(wait_us / 1000 / portTICK_PERIOD_MS);

      if (ticks > 0) {
        vTaskDelay(ticks);
      } else {
        taskYIELD();
      }
    }
  }

  /* ---- Het thoi gian tham chieu. Xac nhan THUC SU toi dich: vi tri thuc
   *      trong dung sai VA motor khong con MOTIONING. ---- */
  int64_t deadline =
      esp_timer_get_time() +
      (int64_t)(((T * 0.5 > TRAJ_SETTLE_MIN_S) ? T * 0.5 : TRAJ_SETTLE_MIN_S) *
                1e6);

  while (true) {
    if (s_cancel) {
      return SEG_CANCEL;
    }

    bool all_arrived = true;
    int worst_axis = -1;
    double worst_err = 0.0;

    for (int a = 0; a < TRAJ_AXES; a++) {
      uint8_t id = s_servo_ids[a];
      uint32_t st;
      int32_t act;

      esp_err_t err = ezservo_get_axis_status(id, &st, TRAJ_BUS_TIMEOUT_MS);

      if (err != ESP_OK) {
        if (bus_result(&ax[a], err, id, "doc status 0x40")) {
          return SEG_FAIL;
        }

        all_arrived = false;
        continue;
      }

      bool limit;

      if (!check_flags(id, st, &limit)) {
        g_limit_fail = limit;
        return SEG_FAIL;
      }

      if (!ax[a].moves) {
        continue;
      }

      err = ezservo_get_actual_pos(id, &act, TRAJ_BUS_TIMEOUT_MS);

      if (err != ESP_OK) {
        if (bus_result(&ax[a], err, id, "doc vi tri 0x53")) {
          return SEG_FAIL;
        }

        all_arrived = false;
        continue;
      }

      double final_pulse = chk->pulse_end[a];
      double rem = final_pulse - (double)act;
      double rem_units = fabs(traj_pulse_to_drive(r, a, rem));
      int k = ax[a].stage;

      if (rem_units > worst_err) {
        worst_err = rem_units;
        worst_axis = a;
      }

      // Truc con o chang truoc (bi tre nhieu): sang chang cuoi khi toi cuc tri
      if (k < ax[a].nstage - 1) {
        int32_t tk = (int32_t)lround(chk->stage_end_pulse[a][k]);

        all_arrived = false;

        if (labs((long)act - (long)tk) <=
                (long)ceil(fabs(traj_drive_to_pulse(r, a, TRAJ_STAGE_TOL))) &&
            !(st & EZSERVO_FLAG_MOTIONING)) {
          int32_t nt = (int32_t)lround(chk->stage_end_pulse[a][k + 1]);

          if (ezservo_move_abs_pos(id, nt, (uint32_t)TRAJ_OVERRIDE_MIN_PPS,
                                   TRAJ_BUS_TIMEOUT_MS) == ESP_OK) {
            ax[a].stage = k + 1;
            ax[a].dir = stage_dir(chk, a, k + 1);
            axis_started(p, &ax[a], a, T);
          }
        }

        continue;
      }

      bool in_tol = rem_units <= TRAJ_ARRIVE_TOL;

      if (!in_tol || (st & EZSERVO_FLAG_MOTIONING)) {
        all_arrived = false;
      }

      /*
       * Con xa dich:
       *   - motor van MOTIONING: truc nhanh thu tang toc de bat kip (0x3A);
       *   - motor KHONG MOTIONING (da dung truoc dich): KHONG gui 0x3A, khoi
       *     dong lai bang 0x34 toi dich cuoi (sau thoi gian cho cua lan 0x34
       *     truoc, toi da TRAJ_RESTART_MAX lan).
       */
      if (!in_tol) {
        double v = fabs(rem) * 2.0;
        double vmax = 0.2 * p->lim.max_pps[a];

        if (v < TRAJ_OVERRIDE_MIN_PPS) {
          v = TRAJ_OVERRIDE_MIN_PPS;
        }

        if (v > vmax) {
          v = vmax;
        }

        if ((st & EZSERVO_FLAG_MOTIONING)) {
          if (!ax[a].slow && ax[a].st != AXS_STARTING) {
            (void)ezservo_velocity_override(id, (uint32_t)lround(v),
                                            TRAJ_BUS_TIMEOUT_MS);
          }
        } else if ((esp_timer_get_time() - ax[a].t_cmd_us) >= ax[a].hold_us) {
          evctx_t ec = {.seg = si,
                        .t = T,
                        .T = T,
                        .act = act,
                        .target = (int32_t)lround(final_pulse),
                        .ref = final_pulse,
                        .ref_pps = 0.0,
                        .cmd_pps = v,
                        .flags = st,
                        .flags_ok = true,
                        .resp = 0,
                        .count = ax[a].refuse};

          if (axis_restart(p, &ax[a], a, &ec, (uint32_t)lround(v))) {
            return SEG_FAIL;
          }
        }
      }
    }

    if (all_arrived) {
      return SEG_OK;
    }

    if (esp_timer_get_time() > deadline) {
      set_fail("not_arrived",
               "het thoi gian cho toi dich: truc %d con lech %.2f do/mm "
               "(dung sai %.1f)",
               worst_axis + 1, worst_err, TRAJ_ARRIVE_TOL);
      return SEG_FAIL;
    }

    vTaskDelay(pdMS_TO_TICKS(50));
  }
}

/* ============================================================================
 * [4] TASK + STATE MACHINE
 * ============================================================================
 */

/* ---- In nhat ky chan doan (CHI sau khi chay xong: khong lam tre RS485) ---- */
static const char *ev_title(uint8_t kind) {
  switch (kind) {
  case EV_REFUSE:
    return "0x3A BI DRIVER TU CHOI";
  case EV_NOT_MOVING:
    return "MOTOR KHONG CHAY / DUNG TRUOC DICH";
  default:
    return "KHOI DONG LAI CHANG (0x34)";
  }
}

static void print_event(int i) {
  const ev_t *e = &s_ev[i];
  double track = (double)e->act - (double)e->ref;

  printf("TRAJ SU KIEN #%d: %s\n", i + 1, ev_title(e->kind));
  printf("  ID: %u  Lenh: %s  Phan hoi: 0x%02X\n", e->id,
         e->kind == EV_RESTART ? "0x34" : "0x3A", e->resp);
  printf("  Doan: %u  Thoi gian: %.3f / %.3f s  Lien tiep: %u\n",
         (unsigned)e->seg + 1, e->t_ms / 1000.0, e->T_ms / 1000.0, e->count);
  printf("  Xung tham chieu: %ld  Xung thuc: %ld  Xung dich chang: %ld\n",
         (long)e->ref, (long)e->act, (long)e->target);
  printf("  Toc do tham chieu: %ld pps  Toc do lenh: %ld pps\n",
         (long)e->ref_pps, (long)e->cmd_pps);

  if (e->flags_ok) {
    printf("  Servo ON: %d  MOTIONING: %d  Alarm: %d  Limit: %d  EStop: %d "
           "(status 0x%08lX)\n",
           !!(e->flags & EZSERVO_FLAG_SERVO_ON),
           !!(e->flags & EZSERVO_FLAG_MOTIONING),
           !!(e->flags & EZSERVO_FLAG_ERROR_ALL),
           !!(e->flags & (EZSERVO_FLAG_HW_POS_LIMIT | EZSERVO_FLAG_HW_NEG_LIMIT)),
           !!(e->flags & EZSERVO_FLAG_EMG_STOP), (unsigned long)e->flags);
  } else {
    printf("  Trang thai 0x40: khong doc duoc\n");
  }

  printf("  Sai so bam: %.0f xung\n", track);
}

static void print_diag(bool all) {
  traj_status_t st;

  traj_exec_get_status(&st);
  printf("TRAJ TONG KET: bam max %.2f/%.2f/%.2f/%.2f (do|mm), Cartesian max "
         "%.2f mm / %.2f do, tre %lu chu ky (max %.1f ms), 0x3A bi tu choi "
         "%lu, khoi dong lai %lu\n",
         st.max_track[0], st.max_track[1], st.max_track[2], st.max_track[3],
         st.max_cart_mm, st.max_cart_deg, (unsigned long)st.overruns,
         st.max_late_ms, (unsigned long)st.refusals,
         (unsigned long)st.restarts);

  int n = s_ev_n;
  int from = 0;

  if (!all && n > TRAJ_EVENT_PRINT) {
    from = n - TRAJ_EVENT_PRINT; // in cac su kien cuoi (gan thoi diem loi)
    printf("  (%d su kien dau bi bo qua, xem day du: Q LOG)\n", from);
  }

  for (int i = from; i < n; i++) {
    print_event(i);
  }

  if (s_ev_lost > 0) {
    printf("  (mat %lu su kien: nhat ky day)\n", (unsigned long)s_ev_lost);
  }
}

static void finish(traj_state_t st, const char *reason, const char *detail) {
  portENTER_CRITICAL(&s_mux);
  s_status.state = st;
  s_status.segment = -1;
  strlcpy(s_status.reason, reason, sizeof(s_status.reason));
  strlcpy(s_status.detail, detail, sizeof(s_status.detail));
  portEXIT_CRITICAL(&s_mux);
}

static void traj_task(void *arg) {
  (void)arg;

  g_limit_fail = false;
  s_fail_reason[0] = '\0';
  s_fail_detail[0] = '\0';

  // Nhat ky moi cho lan chay nay; giam mau de ca lan chay nam trong bo dem
  s_ev_n = 0;
  s_ev_lost = 0;
  s_log_n = 0;
  s_log_cycle = 0;
  {
    double total = 0.0;

    for (int i = 0; i < 2; i++) {
      if (s_plan.run[i]) {
        total += s_plan.seg[i].T;
      }
    }

    double cycles = total * 1000.0 / (double)s_plan.period_ms;

    s_log_every = (uint32_t)ceil(cycles / (double)TRAJ_LOG_SAMPLES);

    if (s_log_every < 1) {
      s_log_every = 1;
    }
  }
  s_log_valid = true;

  // Khong in ESP_LOGE moi lan driver tu choi (UART cham -> tre chu ky);
  // loi duoc ghi vao nhat ky va in sau khi chay xong.
  ezservo_set_quiet_reject(true);

  seg_rc_t rc = SEG_OK;

  for (int si = 0; si < 2 && rc == SEG_OK; si++) {
    if (!s_plan.run[si]) {
      continue;
    }

    status_state(si == 0 ? TRAJ_ST_APPROACH_P1 : TRAJ_ST_MOVE_P1_P2, si,
                 s_plan.seg[si].T);
    printf("TRAJ: %s, T=%.2f s, chu ky %lu ms\n",
           si == 0 ? (s_plan.joint_approach ? "ve P1 (noi suy khop, thoat ky di)"
                                            : "ve P1")
                   : "P1 -> P2",
           s_plan.seg[si].T, (unsigned long)s_plan.period_ms);

    rc = run_segment(si);
  }

  const char *state;
  const char *reason = "";
  const char *detail = "";

  if (rc == SEG_OK) {
    state = "done";
  } else if (rc == SEG_CANCEL) {
    stop_all(s_cancel_emg);
    state = "stopped";
    reason = s_cancel_emg ? "emergency_stop" : "stop";
    detail = "bi huy boi lenh dung";
  } else {
    stop_all(g_limit_fail || strcmp(s_fail_reason, "alarm") == 0 ||
             strcmp(s_fail_reason, "emergency") == 0);
    state = "error";
    reason = s_fail_reason;
    detail = s_fail_detail;
  }

  // Dong bo goc luu (s_joint) tu ENCODER, khong tu lenh: sau dung / loi / xong
  if (rc != SEG_OK) {
    vTaskDelay(pdMS_TO_TICKS(s_cancel_emg ? 50 : 400)); // doi motor dung han
  }

  int32_t act[TRAJ_AXES];

  if (read_actual(act, SERVO_TIMEOUT_MS, NULL) == ESP_OK) {
    robot_joint_state_t hand;

    actual_to_hand(act, &hand);
    robot_joint_store_hand(&hand);
  } else {
    ESP_LOGW(TAG, "khong doc duoc vi tri thuc de dong bo goc luu");
  }

  finish(rc == SEG_OK       ? TRAJ_ST_DONE
         : rc == SEG_CANCEL ? TRAJ_ST_STOPPED
                            : TRAJ_ST_ERROR,
         reason, detail);

  ezservo_set_quiet_reject(false);

  if (rc == SEG_OK) {
    printf("TRAJ: HOAN THANH, da toi P2 (vi tri thuc xac nhan)\n");
  } else if (rc == SEG_CANCEL) {
    printf("TRAJ: DA DUNG (%s)\n", reason);
  } else {
    printf("TRAJ: LOI [%s] %s\n", reason, detail);
  }

  print_diag(false);

  json_api_event_traj_done(state, reason, detail);

  s_busy = false;
  vTaskDelete(NULL);
}

/* ============================================================================
 * [5] API
 * ============================================================================
 */

bool traj_exec_busy(void) { return s_busy; }

void traj_exec_get_status(traj_status_t *out) {
  portENTER_CRITICAL(&s_mux);
  *out = s_status;
  portEXIT_CRITICAL(&s_mux);
}

void traj_exec_cancel(bool emergency) {
  if (!s_busy) {
    return;
  }

  if (emergency) {
    s_cancel_emg = true;
  }

  s_cancel = true;
}

esp_err_t traj_exec_start(const traj_request_t *req, bool dry_run,
                          traj_plan_info_t *info) {
  traj_plan_info_t local;

  if (info == NULL) {
    info = &local;
  }

  if (req == NULL) {
    memset(info, 0, sizeof(*info));
    info_fail(info, "bad_input", "thieu yeu cau");
    return ESP_ERR_INVALID_ARG;
  }

  portENTER_CRITICAL(&s_mux);
  bool was_busy = s_busy;

  if (!was_busy) {
    s_busy = true;
    s_cancel = false;
    s_cancel_emg = false;
  }

  portEXIT_CRITICAL(&s_mux);

  if (was_busy) {
    memset(info, 0, sizeof(*info));
    info_fail(info, "busy", "dang chay quy dao, dung (S / X) truoc");
    return ESP_ERR_INVALID_STATE;
  }

  esp_err_t err;

  if (dry_run) {
    static plan_t dry; // kich thuoc > 1 KB, khong dat tren stack
    err = plan_build(req, &dry, info);
    s_busy = false;
    return err;
  }

  err = plan_build(req, &s_plan, info);

  if (err == ESP_OK && s_cancel) {
    info_fail(info, "cancelled", "bi dung trong luc kiem tra");
    err = ESP_ERR_INVALID_STATE;
  }

  if (err != ESP_OK) {
    s_busy = false;
    return err;
  }

  status_reset(&s_plan);
  status_state(s_plan.run[0] ? TRAJ_ST_APPROACH_P1 : TRAJ_ST_MOVE_P1_P2,
               s_plan.run[0] ? 0 : 1, s_plan.seg[s_plan.run[0] ? 0 : 1].T);

  if (xTaskCreate(traj_task, "traj", 6144, NULL, 5, NULL) != pdPASS) {
    info_fail(info, "no_memory", "khong tao duoc task quy dao");
    finish(TRAJ_ST_ERROR, "no_memory", "khong tao duoc task quy dao");
    s_busy = false;
    return ESP_ERR_NO_MEM;
  }

  return ESP_OK;
}

/* ============================================================================
 * [6] LENH TEXT Q
 * ============================================================================
 */

static void print_info(const traj_plan_info_t *info) {
  printf("  vi tri bat dau (tu 0x53): x=%.2f y=%.2f z=%.2f phi=%.2f\n",
         info->start_pose[0], info->start_pose[1], info->start_pose[2],
         info->start_pose[3]);
  printf("  bus: doc 4 truc %.1f ms -> chu ky %lu ms\n", info->bus_round_ms,
         (unsigned long)info->period_ms);
  printf("  driver: Axis Max Speed %.0f/%.0f/%.0f/%.0f pps, Acc Time "
         "%lu/%lu/%lu/%lu ms, Dec Time %lu/%lu/%lu/%lu ms\n",
         info->drv_max_pps[0], info->drv_max_pps[1], info->drv_max_pps[2],
         info->drv_max_pps[3], (unsigned long)info->drv_acc_ms[0],
         (unsigned long)info->drv_acc_ms[1], (unsigned long)info->drv_acc_ms[2],
         (unsigned long)info->drv_acc_ms[3], (unsigned long)info->drv_dec_ms[0],
         (unsigned long)info->drv_dec_ms[1], (unsigned long)info->drv_dec_ms[2],
         (unsigned long)info->drv_dec_ms[3]);
  printf("  doan hien tai->P1: %s\n",
         info->approach_skipped
             ? "BO QUA (da o P1)"
             : (info->approach_joint
                    ? "chay bang noi suy KHOP (dang o diem ky di, thoat ky di)"
                    : "chay (duong thang Cartesian)"));

  for (int s = 0; s < 2; s++) {
    if (!info->seg_valid[s]) {
      continue;
    }

    printf("  doan %s: peak pps %.0f/%.0f/%.0f/%.0f, chang %d/%d/%d/%d\n",
           s == 0 ? "->P1 " : "P1->P2", info->peak_pps[s][0],
           info->peak_pps[s][1], info->peak_pps[s][2], info->peak_pps[s][3],
           info->stages[s][0], info->stages[s][1], info->stages[s][2],
           info->stages[s][3]);
  }
}

static void print_status(void) {
  traj_status_t st;

  traj_exec_get_status(&st);
  printf("TRAJ %s", traj_exec_state_name(st.state));

  if (st.segment >= 0) {
    printf(" doan %d: %.2f/%.2f s, tong %.0f%%", st.segment, st.seg_time,
           st.seg_T, st.progress * 100.0);
  }

  printf(", chu ky %lu ms, %lu vong, tre %lu (max %.1f ms)\n",
         (unsigned long)st.period_ms, (unsigned long)st.cycles,
         (unsigned long)st.overruns, st.max_late_ms);
  printf("  sai so bam max (do/mm): %.2f / %.2f / %.2f / %.2f\n",
         st.max_track[0], st.max_track[1], st.max_track[2], st.max_track[3]);
  printf("  sai so Cartesian max: %.2f mm / %.2f do; 0x3A bi tu choi %lu, khoi "
         "dong lai %lu\n",
         st.max_cart_mm, st.max_cart_deg, (unsigned long)st.refusals,
         (unsigned long)st.restarts);

  if (st.reason[0] != '\0') {
    printf("  [%s] %s\n", st.reason, st.detail);
  }
}

// Q LOG: in nhat ky lan chay truoc (chi khi khong chay, de khong lam tre bus)
static void print_log(void) {
  if (s_busy) {
    printf("TRAJ dang chay: doi xong roi dung Q LOG\n");
    return;
  }

  if (!s_log_valid) {
    printf("TRAJ: chua co nhat ky (chua chay quy dao nao)\n");
    return;
  }

  print_diag(true);
  printf("TRAJ NHAT KY MAU (%d mau, cach %lu chu ky):\n", s_log_n,
         (unsigned long)s_log_every);
  printf("seg,t_ms,ref1,ref2,ref3,ref4,act1,act2,act3,act4,cmd1,cmd2,cmd3,"
         "cmd4,cart_mm\n");

  for (int i = 0; i < s_log_n; i++) {
    const smp_t *m = &s_log[i];

    printf("%u,%lu,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%.2f\n",
           (unsigned)m->seg + 1, (unsigned long)m->t_ms, (long)m->ref[0],
           (long)m->ref[1], (long)m->ref[2], (long)m->ref[3], (long)m->act[0],
           (long)m->act[1], (long)m->act[2], (long)m->act[3], (long)m->cmd[0],
           (long)m->cmd[1], (long)m->cmd[2], (long)m->cmd[3], (double)m->cart_mm);
  }
}

void traj_exec_cmd_text(int argc, char **argv) {
  const char *usage =
      "Cu phap: Q <x1> <y1> <z1> <phi1> <x2> <y2> <z2> <phi2> <T1> <T2>\n"
      "         Q C <10 so>   (chi kiem tra, khong chay)\n"
      "         Q ?           (trang thai)\n"
      "         Q LOG         (nhat ky chan doan lan chay truoc)\n";

  if (argc == 1 && strcmp(argv[0], "?") == 0) {
    print_status();
    return;
  }

  if (argc == 1 && (strcmp(argv[0], "LOG") == 0 || strcmp(argv[0], "log") == 0)) {
    print_log();
    return;
  }

  bool dry = false;

  if (argc == 11 && (argv[0][0] == 'C' || argv[0][0] == 'c') &&
      argv[0][1] == '\0') {
    dry = true;
    argc--;
    argv++;
  }

  if (argc != 10) {
    printf("%s", usage);
    return;
  }

  double v[10];

  for (int i = 0; i < 10; i++) {
    char *end = NULL;

    v[i] = strtod(argv[i], &end);

    if (end == argv[i] || *end != '\0' || !isfinite(v[i])) {
      printf("Tham so %d khong phai so: %s\n%s", i + 1, argv[i], usage);
      return;
    }
  }

  traj_request_t req;

  for (int i = 0; i < 4; i++) {
    req.p1[i] = v[i];
    req.p2[i] = v[4 + i];
  }

  req.t1 = v[8];
  req.t2 = v[9];

  traj_plan_info_t info;
  esp_err_t err = traj_exec_start(&req, dry, &info);

  if (err != ESP_OK) {
    printf("TRAJ TU CHOI [%s]: %s\n", info.reason, info.detail);
    return;
  }

  printf(dry ? "TRAJ KIEM TRA DAT (chua chay):\n" : "TRAJ BAT DAU:\n");
  print_info(&info);
}
