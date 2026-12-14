/* ============================================================================
 * CHAY QUY DAO LEN ROBOT THAT - CACH A (driver tu chay, moi chang gui 1 lan)
 *
 * MUC LUC
 *   [1] Cau hinh va hang so
 *   [2] Trang thai
 *   [3] Tinh thuan: profile 1 truc, doi don vi khop <-> pulse
 *   [4] Doc trang thai that tu driver
 *   [5] Lap ke hoach + kiem tra (ptp / seq dung chung)
 *   [6] Task chay: gui chang, cho xong, kiem tra den dich
 *   [7] API
 *
 * LUONG: traj_exec_ptp/seq -> read_start (encoder -> khop -> FK) -> thu vien
 *        traj_plan_p2p / traj_seq_plan -> danh sach "move" (dich theo pulse +
 *        thoi gian) -> analyze (toc do/gioi han) -> exec_task -> run_move:
 *        gui 0x80 (hoac 0x34) cho cac truc, poll 0x40 den het MOTIONING.
 * ============================================================================
 */

#include "traj_exec.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "ezservo_protocol.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "TRAJ_EXEC";

/* ============================================================================
 * [1] CAU HINH VA HANG SO
 * ============================================================================
 */

// Thoi gian tang (= giam) toc mac dinh = T / 4 (dinh toc do = 1.33 * delta / T,
// cubic Hermite cua thu vien la 1.5 * delta / T)
#define TE_ACC_FRACTION 0.25

/* Thoi gian tang toc toi da theo toc do (manual Text, parameter 3):
 *   400000 pps -> 14316 ms  (0.0358 ms/pps)
 *    10000 pps ->   356 ms  (0.0356 ms/pps)
 * Lay 80% cua 0.0355 de co du phong: ta[s] <= TE_TA_S_PER_PPS * toc do[pps] */
#define TE_TA_S_PER_PPS (0.0355e-3 * 0.8)

#define TE_MIN_MOVE_PULSE 2      // Truc di < so nay thi bo qua (khong gui lenh)
#define TE_POLL_MS 20            // Chu ky doc co trang thai khi cho chay xong
#define TE_START_GRACE_MS 600    // Gui lenh xong ma khong thay MOTIONING qua thoi gian nay -> loi
#define TE_ARRIVE_TOL_PULSE 100  // Sai so vi tri cho phep khi den dich [pulse]
#define TE_START_TOL_MM 2.0      // PTP nhap diem dau: robot phai o diem do +- so nay
#define TE_START_TOL_DEG 2.0
#define TE_MAX_FAIL_POLLS 3      // So lan doc trang thai loi lien tiep thi dung
#define TE_TIMEOUT_FACTOR 1.3    // Qua T * he so + TE_TIMEOUT_SLACK_S ma chua xong -> dung
#define TE_TIMEOUT_SLACK_S 3.0
#define TE_TASK_STACK 6144
#define TE_TASK_PRIO 5
#define TE_MAX_MOVES (2 * TRAJ_SEQ_MAX_STAGES) // moi chang toi da 2 doan (q_mid)

// Tham so driver (manual Text bang parameter)
#define TE_PARAM_AXIS_MAX_SPEED 1
#define TE_PARAM_AXIS_ACC_TIME 3
#define TE_PARAM_AXIS_DEC_TIME 4

/* ============================================================================
 * [2] TRANG THAI
 * ============================================================================
 */

typedef struct {
  int32_t target[TRAJ_EXEC_AXES]; // Dich tuyet doi [pulse]
  double T;                       // Thoi gian doan [s]
} te_move_t;

typedef struct {
  int32_t pulse[TRAJ_EXEC_AXES];     // Vi tri thuc luc bat dau [pulse]
  robot_joint_state_t q_hand;        // Khop theo quy uoc tinh tay
  robot_ik_target_t pose;            // x y z phi hien tai
  uint32_t vmax[TRAJ_EXEC_AXES];     // Gioi han toc do tung truc [pps]
  uint32_t fixed_acc[TRAJ_EXEC_AXES]; // che do 0x34: tham so Acc Time driver [ms]
} te_start_t;

static struct {
  bool inited;
  traj_exec_cfg_t cfg;
  bool use_ex;
  volatile bool busy;
  volatile bool abort;
  volatile traj_exec_state_t state;
  volatile int cur_move;
  int n_moves;
  te_move_t moves[TE_MAX_MOVES];
  te_start_t start;
  double plan_total_s;
  double measured_total_s;
  esp_err_t last_err;
  char last_msg[96];
} s_te = {.use_ex = true};

static traj_seq_t s_seq; // ~5.7 KB, de static (khong dat tren stack)

/* ============================================================================
 * [3] TINH THUAN
 * ============================================================================
 */

esp_err_t traj_exec_calc_profile(double d_pulse, double T, uint32_t vmax,
                                 uint32_t fixed_acc_ms,
                                 traj_exec_profile_t *out)
{
  if (out == NULL || !(T > 0.0) || !(d_pulse >= 0.0))
  {
    return ESP_ERR_INVALID_ARG;
  }

  double ta;

  if (fixed_acc_ms > 0)
  {
    ta = (double)fixed_acc_ms / 1000.0;

    if (ta > T / 2.0)
    {
      return ESP_ERR_INVALID_ARG;
    }
  }
  else
  {
    /* Rang buoc cua driver: ta <= c * v, v = d / (T - ta)
     *   <=> ta * (T - ta) <= c * d
     * ta * (T - ta) tang theo ta khi ta < T/2 nen nghiem la:
     *   ta = (T - sqrt(T^2 - 4*c*d)) / 2   (khi ta = T/4 chua thoa) */
    ta = T * TE_ACC_FRACTION;

    double c_d = TE_TA_S_PER_PPS * d_pulse;

    if (ta * (T - ta) > c_d)
    {
      ta = (T - sqrt(T * T - 4.0 * c_d)) / 2.0;
    }

    double ms = floor(ta * 1000.0);

    if (ms < (double)EZSERVO_EX_TIME_MIN_MS)
    {
      ms = (double)EZSERVO_EX_TIME_MIN_MS;
    }

    if (ms > (double)EZSERVO_EX_TIME_MAX_MS)
    {
      ms = (double)EZSERVO_EX_TIME_MAX_MS;
    }

    ta = ms / 1000.0;

    if (ta > T / 2.0)
    {
      return ESP_ERR_INVALID_ARG;
    }
  }

  double v = floor(d_pulse / (T - ta) + 0.5); // lam tron gan nhat (pps nguyen)

  if (v < 1.0)
  {
    v = 1.0;
  }

  /* Gioi han kieu so de khong tran uint32 khi T rat nho */
  out->over_limit = (v > (double)vmax);
  out->acc_too_long = (fixed_acc_ms > 0) &&
                      (ta > (TE_TA_S_PER_PPS / 0.8) * v + 0.001);
  out->speed_pps = (v > 4294967000.0) ? 4294967000u : (uint32_t)v;
  out->acc_ms = (uint16_t)lround(ta * 1000.0);

  return ESP_OK;
}

double traj_exec_min_time(double d_pulse, uint32_t vmax)
{
  if (vmax == 0)
  {
    return INFINITY;
  }

  // v = d / (T - T/4) <= vmax  ->  T >= d / (0.75 * vmax)
  return d_pulse / ((1.0 - TE_ACC_FRACTION) * (double)vmax);
}

/*
 * hand_to_pulses: khop theo quy uoc TINH TAY (q1,q2,q4 do; q3 mm) -> pulse
 * tuyet doi cua 4 driver. Giong luong K/F trong main.c:
 *   servo_i = tay_i * sign_i ; goc gui servo 2 = servo_q1 + servo_q2
 *   -> goc truc dong co (nhan ty so truyen; q3: mm -> vong vitme)
 *   -> pulse = goc * pulse_per_rev / 360
 * Tra false neu vuot gioi han vi tri driver.
 */
static bool hand_to_pulses(const robot_joint_state_t *h,
                           int32_t out[TRAJ_EXEC_AXES])
{
  const traj_exec_cfg_t *c = &s_te.cfg;

  double s1 = h->q1 * c->sign[0];
  double s2 = h->q2 * c->sign[1];
  double drive[TRAJ_EXEC_AXES] = {s1, s1 + s2, h->q3 * c->sign[2],
                                  h->q4 * c->sign[3]};

  for (int i = 0; i < TRAJ_EXEC_AXES; i++)
  {
    double motor_deg;

    if (i == 2)
    {
      motor_deg = drive[i] / c->q3_mm_per_rev * c->gear[i] * 360.0;
    }
    else
    {
      motor_deg = drive[i] * c->gear[i];
    }

    double p = motor_deg * c->pulse_per_rev / 360.0;

    if (!isfinite(p) || fabs(p) > (double)c->max_pulse)
    {
      return false;
    }

    out[i] = (int32_t)lround(p);
  }

  return true;
}

// pulses_to_hand: nghich dao cua hand_to_pulses
static void pulses_to_hand(const int32_t p[TRAJ_EXEC_AXES],
                           robot_joint_state_t *h)
{
  const traj_exec_cfg_t *c = &s_te.cfg;
  double drive[TRAJ_EXEC_AXES];

  for (int i = 0; i < TRAJ_EXEC_AXES; i++)
  {
    double motor_deg = (double)p[i] * 360.0 / c->pulse_per_rev;

    if (i == 2)
    {
      drive[i] = motor_deg / 360.0 / c->gear[i] * c->q3_mm_per_rev;
    }
    else
    {
      drive[i] = motor_deg / c->gear[i];
    }
  }

  double s1 = drive[0];
  double s2 = drive[1] - drive[0];

  h->q1 = s1 * c->sign[0];
  h->q2 = s2 * c->sign[1];
  h->q3 = drive[2] * c->sign[2];
  h->q4 = drive[3] * c->sign[3];
}

/* ============================================================================
 * [4] DOC TRANG THAI THAT TU DRIVER
 * ============================================================================
 */

static void set_msg(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

static void set_msg(const char *fmt, ...)
{
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(s_te.last_msg, sizeof(s_te.last_msg), fmt, ap);
  va_end(ap);
}

// Dung ca 4 truc co giam toc (0x31). Loi tung truc bi bo qua (dang dung roi).
static void stop_all(void)
{
  for (int i = 0; i < TRAJ_EXEC_AXES; i++)
  {
    (void)ezservo_move_stop(s_te.cfg.ids[i], s_te.cfg.timeout_ms);
  }
}

static esp_err_t read_all_pos(int32_t out[TRAJ_EXEC_AXES])
{
  for (int i = 0; i < TRAJ_EXEC_AXES; i++)
  {
    esp_err_t err = ESP_FAIL;

    for (int retry = 0; retry < 2 && err != ESP_OK; retry++)
    {
      err = ezservo_get_actual_pos(s_te.cfg.ids[i], &out[i],
                                   s_te.cfg.timeout_ms);
    }

    if (err != ESP_OK)
    {
      set_msg("Doc vi tri ID %u loi: %s", s_te.cfg.ids[i], esp_err_to_name(err));
      return err;
    }
  }

  return ESP_OK;
}

static void publish_joint(const int32_t pulse[TRAJ_EXEC_AXES])
{
  if (s_te.cfg.on_joint == NULL)
  {
    return;
  }

  robot_joint_state_t h;
  robot_joint_state_t servo;

  pulses_to_hand(pulse, &h);

  servo.q1 = h.q1 * s_te.cfg.sign[0];
  servo.q2 = h.q2 * s_te.cfg.sign[1];
  servo.q3 = h.q3 * s_te.cfg.sign[2];
  servo.q4 = h.q4 * s_te.cfg.sign[3];

  s_te.cfg.on_joint(&servo);
}

/*
 * read_start: kiem tra 4 driver san sang + doc vi tri that, doi sang khop
 * (quy uoc tinh tay), tinh FK ra x y z phi. Day la DIEM DAU cua quy dao.
 */
static esp_err_t read_start(te_start_t *st)
{
  const traj_exec_cfg_t *c = &s_te.cfg;

  for (int i = 0; i < TRAJ_EXEC_AXES; i++)
  {
    uint32_t flags = 0;
    esp_err_t err = ezservo_get_axis_status(c->ids[i], &flags, c->timeout_ms);

    if (err != ESP_OK)
    {
      printf("[TRAJ] ID %u: doc trang thai loi (%s)\n", c->ids[i],
             esp_err_to_name(err));
      return ESP_ERR_INVALID_STATE;
    }

    const char *why = NULL;

    if (!(flags & EZSERVO_FLAG_SERVO_ON))
    {
      why = "Servo dang OFF (dung O ALL ON)";
    }
    else if (flags & EZSERVO_FLAG_ERROR_ALL)
    {
      why = "dang co ALARM (dung E ALL de reset)";
    }
    else if (flags & EZSERVO_FLAG_EMG_STOP)
    {
      why = "dang EMERGENCY STOP";
    }
    else if (flags & (EZSERVO_FLAG_HW_POS_LIMIT | EZSERVO_FLAG_HW_NEG_LIMIT))
    {
      why = "dang cham Limit";
    }
    else if (flags & EZSERVO_FLAG_MOTIONING)
    {
      why = "dang chay";
    }

    if (why != NULL)
    {
      printf("[TRAJ] ID %u %s -> khong chay quy dao\n", c->ids[i], why);
      return ESP_ERR_INVALID_STATE;
    }
  }

  for (int i = 0; i < TRAJ_EXEC_AXES; i++)
  {
    int32_t v = 0;
    st->vmax[i] = c->max_speed_pps;

    if (ezservo_get_parameter(c->ids[i], TE_PARAM_AXIS_MAX_SPEED, &v,
                              c->timeout_ms) == ESP_OK &&
        v > 0 && (uint32_t)v < st->vmax[i])
    {
      st->vmax[i] = (uint32_t)v;
    }

    st->fixed_acc[i] = 0;

    if (!s_te.use_ex)
    {
      int32_t acc = 0;
      int32_t dec = 0;

      if (ezservo_get_parameter(c->ids[i], TE_PARAM_AXIS_ACC_TIME, &acc,
                                c->timeout_ms) != ESP_OK ||
          ezservo_get_parameter(c->ids[i], TE_PARAM_AXIS_DEC_TIME, &dec,
                                c->timeout_ms) != ESP_OK ||
          acc < 1 || dec < 1)
      {
        printf("[TRAJ] ID %u: khong doc duoc Acc/Dec Time cua driver\n",
               c->ids[i]);
        return ESP_ERR_INVALID_STATE;
      }

      if (acc != dec)
      {
        printf("[TRAJ] ID %u: Acc Time (%d) != Dec Time (%d) ms, dung Acc\n",
               c->ids[i], (int)acc, (int)dec);
      }

      st->fixed_acc[i] = (uint32_t)acc;
    }
  }

  if (read_all_pos(st->pulse) != ESP_OK)
  {
    printf("[TRAJ] %s\n", s_te.last_msg);
    return ESP_ERR_INVALID_STATE;
  }

  pulses_to_hand(st->pulse, &st->q_hand);

  robot_fk_config_t fk = {.l0 = c->traj.geom.l0,
                          .l1 = c->traj.geom.l1,
                          .l2 = c->traj.geom.l2,
                          .l3 = c->traj.geom.l3,
                          .k = c->traj.geom.k};
  robot_fk_result_t res;

  if (robot_fk_calculate(&fk, &st->q_hand, &res) != ESP_OK)
  {
    printf("[TRAJ] FK that bai\n");
    return ESP_FAIL;
  }

  st->pose.x = res.position.x;
  st->pose.y = res.position.y;
  st->pose.z = res.position.z;
  st->pose.phi = st->q_hand.q1 + st->q_hand.q2 + st->q_hand.q4;

  return ESP_OK;
}

/* ============================================================================
 * [5] LAP KE HOACH + KIEM TRA
 * ============================================================================
 */

static esp_err_t add_move(const robot_joint_state_t *q_hand, double T)
{
  if (s_te.n_moves >= TE_MAX_MOVES)
  {
    printf("[TRAJ] Qua nhieu doan (toi da %d)\n", TE_MAX_MOVES);
    return ESP_ERR_INVALID_SIZE;
  }

  te_move_t *m = &s_te.moves[s_te.n_moves];

  if (!hand_to_pulses(q_hand, m->target))
  {
    printf("[TRAJ] Doan %d vuot gioi han vi tri driver (%ld pulse)\n",
           s_te.n_moves + 1, (long)s_te.cfg.max_pulse);
    return ESP_ERR_INVALID_ARG;
  }

  m->T = T;
  s_te.n_moves++;
  s_te.plan_total_s += T;

  return ESP_OK;
}

// Doan co q_mid (rat hiem) tach 2 doan T/2, dung o giua
static esp_err_t add_plan(const traj_plan_t *p)
{
  if (p->use_mid)
  {
    esp_err_t err = add_move(&p->q_mid, p->duration / 2.0);

    if (err != ESP_OK)
    {
      return err;
    }

    return add_move(&p->q_end, p->duration / 2.0);
  }

  return add_move(&p->q_end, p->duration);
}

/*
 * analyze: voi moi doan tinh toc do + thoi gian tang toc tung truc (xuat phat
 * tu dich cua doan truoc, doan dau tu vi tri thuc), so voi gioi han.
 * Tra ESP_ERR_INVALID_ARG neu co truc vuot toc do / profile khong lap duoc.
 */
static esp_err_t analyze(const te_start_t *st)
{
  int32_t prev[TRAJ_EXEC_AXES];
  esp_err_t result = ESP_OK;

  memcpy(prev, st->pulse, sizeof(prev));

  printf("[TRAJ] %d doan, tong %.3f s, %s\n", s_te.n_moves, s_te.plan_total_s,
         s_te.use_ex ? "frame 0x80" : "frame 0x34 (Acc/Dec cua driver)");

  for (int k = 0; k < s_te.n_moves; k++)
  {
    const te_move_t *m = &s_te.moves[k];

    printf("  #%02d T=%6.3fs", k + 1, m->T);

    for (int i = 0; i < TRAJ_EXEC_AXES; i++)
    {
      double d = fabs((double)m->target[i] - (double)prev[i]);

      if (d < TE_MIN_MOVE_PULSE)
      {
        printf("  q%d: -", i + 1);
        continue;
      }

      traj_exec_profile_t pr;
      esp_err_t err = traj_exec_calc_profile(d, m->T, st->vmax[i],
                                             st->fixed_acc[i], &pr);

      if (err != ESP_OK)
      {
        printf("  q%d: KHONG LAP DUOC profile (T=%.3f s, Acc Time=%u ms)", i + 1,
               m->T, (unsigned)st->fixed_acc[i]);
        result = ESP_ERR_INVALID_ARG;
        continue;
      }

      printf("  q%d: %u pps/%u ms (%.0f%%)", i + 1, (unsigned)pr.speed_pps,
             (unsigned)pr.acc_ms, 100.0 * pr.speed_pps / st->vmax[i]);

      if (pr.acc_too_long)
      {
        printf(" Acc Time driver %u ms qua lon cho toc do nay (toi da ~%.0f ms):"
               " giam parameter 3/4 hoac dung TEX 1",
               (unsigned)pr.acc_ms, 0.0355 * pr.speed_pps);
        result = ESP_ERR_INVALID_ARG;
      }

      if (pr.over_limit)
      {
        printf(" VUOT %u pps, can T >= %.2f s", (unsigned)st->vmax[i],
               ceil(traj_exec_min_time(d, st->vmax[i]) * 100.0) / 100.0);
        result = ESP_ERR_INVALID_ARG;
      }
    }

    printf("\n");
    memcpy(prev, m->target, sizeof(prev));
  }

  if (result != ESP_OK)
  {
    printf("[TRAJ] TU CHOI: tang T (hoac giam quang duong) roi thu lai.\n");
  }

  return result;
}

/* ============================================================================
 * [6] TASK CHAY
 * ============================================================================
 */

/*
 * boundary_check: o RANH GIOI giua 2 doan: doc vi tri thuc cua 4 truc, so voi
 * dich doan truoc (expect, NULL neu la doan dau) va cap nhat s_joint.
 */
static esp_err_t boundary_check(const int32_t *expect,
                                int32_t act[TRAJ_EXEC_AXES])
{
  esp_err_t err = read_all_pos(act);

  if (err != ESP_OK)
  {
    return err;
  }

  publish_joint(act);

  if (expect == NULL)
  {
    return ESP_OK;
  }

  for (int i = 0; i < TRAJ_EXEC_AXES; i++)
  {
    long e = labs((long)act[i] - (long)expect[i]);

    if (e > TE_ARRIVE_TOL_PULSE)
    {
      set_msg("ID %u chua den dich: lech %ld pulse (cho phep %d)",
              s_te.cfg.ids[i], e, TE_ARRIVE_TOL_PULSE);
      return ESP_FAIL;
    }
  }

  return ESP_OK;
}

// Gui lenh chay 1 truc (0x80 hoac 0x34)
static esp_err_t send_axis(int i, int32_t target, const traj_exec_profile_t *pr)
{
  uint8_t id = s_te.cfg.ids[i];

  if (s_te.use_ex)
  {
    return ezservo_move_abs_pos_ex(id, target, pr->speed_pps, pr->acc_ms,
                                   pr->acc_ms, s_te.cfg.timeout_ms);
  }

  return ezservo_move_abs_pos(id, target, pr->speed_pps, s_te.cfg.timeout_ms);
}

/*
 * run_move: chay 1 doan tu vi tri thuc act[] toi m->target[].
 *   1. Moi truc di du xa: tinh v, ta va gui lenh. Thoi gian da mat de gui cac
 *      truc truoc duoc tru vao T cua truc sau de ca 4 cung den dich luc T.
 *   2. Poll 0x40: truc "xong" khi da thay MOTIONING roi het MOTIONING.
 *   3. Bat ky loi nao (alarm, limit, mat giao tiep, qua gio, abort) -> dung 4 truc.
 */
static esp_err_t run_move(int k, const int32_t act[TRAJ_EXEC_AXES],
                          double *measured_s)
{
  const te_move_t *m = &s_te.moves[k];
  const traj_exec_cfg_t *c = &s_te.cfg;
  bool cmd[TRAJ_EXEC_AXES] = {false};
  int64_t t_send[TRAJ_EXEC_AXES] = {0};
  int64_t t_ref = esp_timer_get_time();
  double last_txn_s = 0.006; // uoc luong 1 giao dich 0x80 (~5 ms), cap nhat khi do duoc

  for (int i = 0; i < TRAJ_EXEC_AXES; i++)
  {
    double d = fabs((double)m->target[i] - (double)act[i]);

    if (d < TE_MIN_MOVE_PULSE)
    {
      continue;
    }

    if (s_te.abort)
    {
      stop_all();
      set_msg("Bi dung boi nguoi dung");
      return ESP_ERR_INVALID_STATE;
    }

    int64_t t_now = esp_timer_get_time();
    double budget = m->T - (double)(t_now - t_ref) / 1e6 - last_txn_s;

    if (budget < 0.5 * m->T)
    {
      budget = 0.5 * m->T; // khong de T con lai qua nho
    }

    traj_exec_profile_t pr;
    esp_err_t err = traj_exec_calc_profile(d, budget, s_te.start.vmax[i],
                                           s_te.start.fixed_acc[i], &pr);

    if (err != ESP_OK || pr.over_limit || pr.acc_too_long)
    {
      stop_all();
      set_msg("Doan %d: truc q%d khong dat toc do/thoi gian tang toc (%s)",
              k + 1, i + 1, err != ESP_OK ? "profile" : "vuot gioi han");
      return ESP_ERR_INVALID_ARG;
    }

    err = send_axis(i, m->target[i], &pr);
    t_send[i] = esp_timer_get_time();
    last_txn_s = (double)(t_send[i] - t_now) / 1e6;

    if (err != ESP_OK)
    {
      stop_all();
      set_msg("Gui lenh ID %u loi: %s (status 0x%02X)", c->ids[i],
              esp_err_to_name(err), (unsigned)ezservo_last_status());
      return ESP_FAIL;
    }

    cmd[i] = true;
  }

  bool any = false;

  for (int i = 0; i < TRAJ_EXEC_AXES; i++)
  {
    any = any || cmd[i];
  }

  if (!any)
  {
    *measured_s = 0.0;
    return ESP_OK; // doan nay khong truc nao can di
  }

  bool seen[TRAJ_EXEC_AXES] = {false};
  bool done[TRAJ_EXEC_AXES] = {false};
  int fail_polls[TRAJ_EXEC_AXES] = {0};
  int64_t deadline =
      t_ref + (int64_t)((m->T * TE_TIMEOUT_FACTOR + TE_TIMEOUT_SLACK_S) * 1e6);

  while (true)
  {
    if (s_te.abort)
    {
      stop_all();
      set_msg("Bi dung boi nguoi dung");
      return ESP_ERR_INVALID_STATE;
    }

    int64_t now = esp_timer_get_time();

    if (now > deadline)
    {
      stop_all();
      set_msg("Doan %d qua thoi gian (T=%.2f s)", k + 1, m->T);
      return ESP_ERR_TIMEOUT;
    }

    bool all_done = true;

    for (int i = 0; i < TRAJ_EXEC_AXES; i++)
    {
      if (!cmd[i] || done[i])
      {
        continue;
      }

      uint32_t flags = 0;
      esp_err_t err = ezservo_get_axis_status(c->ids[i], &flags, c->timeout_ms);

      if (err != ESP_OK)
      {
        if (++fail_polls[i] >= TE_MAX_FAIL_POLLS)
        {
          stop_all();
          set_msg("Mat giao tiep ID %u khi dang chay", c->ids[i]);
          return err;
        }

        all_done = false;
        continue;
      }

      fail_polls[i] = 0;

      if (flags & EZSERVO_FLAG_ERROR_ALL)
      {
        stop_all();
        set_msg("ID %u bao ALARM khi dang chay", c->ids[i]);
        return ESP_FAIL;
      }

      if (flags & EZSERVO_FLAG_EMG_STOP)
      {
        stop_all();
        set_msg("ID %u dang EMERGENCY STOP", c->ids[i]);
        return ESP_FAIL;
      }

      if (flags & (EZSERVO_FLAG_HW_POS_LIMIT | EZSERVO_FLAG_HW_NEG_LIMIT))
      {
        stop_all();
        set_msg("ID %u cham Limit khi dang chay", c->ids[i]);
        return ESP_FAIL;
      }

      if (flags & EZSERVO_FLAG_MOTIONING)
      {
        seen[i] = true;
        all_done = false;
        continue;
      }

      if (seen[i])
      {
        done[i] = true;
        continue;
      }

      /* Chua thay MOTIONING lan nao: hoac doan qua ngan da chay xong, hoac
       * truc khong chay. Phan biet bang vi tri thuc. */
      int32_t p = 0;

      if (ezservo_get_actual_pos(c->ids[i], &p, c->timeout_ms) == ESP_OK &&
          labs((long)p - (long)m->target[i]) <= TE_ARRIVE_TOL_PULSE)
      {
        done[i] = true;
        continue;
      }

      if ((now - t_send[i]) / 1000 > TE_START_GRACE_MS)
      {
        stop_all();
        set_msg("ID %u khong chay sau %d ms", c->ids[i], TE_START_GRACE_MS);
        return ESP_FAIL;
      }

      all_done = false;
    }

    if (all_done)
    {
      *measured_s = (double)(esp_timer_get_time() - t_ref) / 1e6;
      return ESP_OK;
    }

    vTaskDelay(pdMS_TO_TICKS(TE_POLL_MS));
  }
}

static void exec_task(void *arg)
{
  (void)arg;

  int32_t act[TRAJ_EXEC_AXES] = {0};
  int32_t expect[TRAJ_EXEC_AXES] = {0};
  bool have_expect = false;
  esp_err_t err = ESP_OK;

  s_te.measured_total_s = 0.0;

  for (int k = 0; k < s_te.n_moves; k++)
  {
    s_te.cur_move = k;

    if (s_te.abort)
    {
      set_msg("Bi dung boi nguoi dung");
      err = ESP_ERR_INVALID_STATE;
      break;
    }

    err = boundary_check(have_expect ? expect : NULL, act);

    if (err != ESP_OK)
    {
      break;
    }

    double measured = 0.0;

    err = run_move(k, act, &measured);

    if (err != ESP_OK)
    {
      break;
    }

    if (measured > 0.0)
    {
      printf("[TRAJ] #%02d/%d xong: ke hoach %.3f s, do duoc ~%.3f s\n", k + 1,
             s_te.n_moves, s_te.moves[k].T, measured);
    }
    else
    {
      printf("[TRAJ] #%02d/%d bo qua (khong truc nao can di)\n", k + 1,
             s_te.n_moves);
    }

    s_te.measured_total_s += measured;
    memcpy(expect, s_te.moves[k].target, sizeof(expect));
    have_expect = true;
  }

  if (err == ESP_OK)
  {
    err = boundary_check(expect, act); // kiem tra dich cuoi + cap nhat s_joint
  }
  else if (read_all_pos(act) == ESP_OK)
  {
    publish_joint(act); // loi giua chung: van cap nhat vi tri thuc
  }

  s_te.last_err = err;

  if (err == ESP_OK)
  {
    s_te.state = TRAJ_EXEC_DONE;
    set_msg("Xong");
    printf("[TRAJ] HOAN TAT: ke hoach %.3f s, do duoc ~%.3f s (chua tinh "
           "khoang nghi giua cac doan)\n",
           s_te.plan_total_s, s_te.measured_total_s);
  }
  else
  {
    s_te.state = s_te.abort ? TRAJ_EXEC_ABORTED : TRAJ_EXEC_FAILED;
    printf("[TRAJ] %s tai doan %d/%d: %s\n", s_te.abort ? "DUNG" : "LOI",
           s_te.cur_move + 1, s_te.n_moves, s_te.last_msg);
  }

  s_te.busy = false;
  vTaskDelete(NULL);
}

static esp_err_t start_task(void)
{
  s_te.abort = false;
  s_te.cur_move = 0;
  s_te.state = TRAJ_EXEC_RUNNING;
  s_te.last_err = ESP_OK;
  set_msg("Dang chay");
  ESP_LOGI(TAG, "Bat dau chay %d doan", s_te.n_moves);

  if (xTaskCreate(exec_task, "traj_exec", TE_TASK_STACK, NULL, TE_TASK_PRIO,
                  NULL) != pdPASS)
  {
    s_te.state = TRAJ_EXEC_FAILED;
    s_te.busy = false;
    printf("[TRAJ] Khong tao duoc task\n");
    return ESP_ERR_NO_MEM;
  }

  return ESP_OK;
}

/* ============================================================================
 * [7] API
 * ============================================================================
 */

esp_err_t traj_exec_init(const traj_exec_cfg_t *cfg)
{
  if (cfg == NULL || cfg->pulse_per_rev <= 0.0 || cfg->q3_mm_per_rev <= 0.0)
  {
    return ESP_ERR_INVALID_ARG;
  }

  s_te.cfg = *cfg;
  s_te.inited = true;
  s_te.busy = false;
  s_te.abort = false;
  s_te.state = TRAJ_EXEC_NEVER;

  return ESP_OK;
}

void traj_exec_set_use_ex(bool use_ex) { s_te.use_ex = use_ex; }
bool traj_exec_get_use_ex(void) { return s_te.use_ex; }
bool traj_exec_busy(void) { return s_te.busy; }
void traj_exec_abort(void) { s_te.abort = true; }
traj_exec_state_t traj_exec_state(void) { return s_te.state; }
const char *traj_exec_last_message(void) { return s_te.last_msg; }

void traj_exec_print_status(void)
{
  static const char *const names[] = {"chua chay", "DANG CHAY", "xong",
                                      "LOI", "da dung"};

  printf("[TRAJ] Trang thai: %s", names[s_te.state]);

  if (s_te.state != TRAJ_EXEC_NEVER)
  {
    printf(", doan %d/%d, %s", s_te.cur_move + 1, s_te.n_moves, s_te.last_msg);
  }

  printf("\n[TRAJ] Frame: %s\n",
         s_te.use_ex ? "0x80 (thoi gian tang/giam toc theo ke hoach)"
                     : "0x34 (Acc/Dec Time luu trong driver)");
}

// Kiem tra chung + doc diem dau. Giu busy = true khi thanh cong.
static esp_err_t prepare(te_start_t *st)
{
  if (!s_te.inited)
  {
    return ESP_ERR_INVALID_STATE;
  }

  if (s_te.busy)
  {
    printf("[TRAJ] Dang chay quy dao (X / S de dung)\n");
    return ESP_ERR_INVALID_STATE;
  }

  s_te.busy = true;
  s_te.n_moves = 0;
  s_te.plan_total_s = 0.0;

  esp_err_t err = read_start(st);

  if (err != ESP_OK)
  {
    s_te.busy = false;
    return err;
  }

  printf("[TRAJ] Vi tri hien tai: x=%.2f y=%.2f z=%.2f phi=%.2f | q1=%.2f "
         "q2=%.2f q3=%.2f q4=%.2f\n",
         st->pose.x, st->pose.y, st->pose.z, st->pose.phi, st->q_hand.q1,
         st->q_hand.q2, st->q_hand.q3, st->q_hand.q4);

  return ESP_OK;
}

// Hoan tat: phan tich toc do, chay (hoac chi kiem tra). Gia dinh busy = true.
static esp_err_t finish_and_run(bool check_only)
{
  esp_err_t err = analyze(&s_te.start);

  if (err != ESP_OK || check_only)
  {
    if (err == ESP_OK)
    {
      printf("[TRAJ] Kiem tra dat (che do check, KHONG chay).\n");
    }

    s_te.busy = false;
    return err;
  }

  return start_task();
}

/*
 * ptp_impl: p0 == NULL -> diem dau = vi tri hien tai cua robot.
 *           p0 != NULL -> nguoi dung nhap diem dau; robot PHAI dang o diem do
 *                         (sai lech <= TE_START_TOL_MM / TE_START_TOL_DEG),
 *                         neu khong thi tu choi, khong chay.
 */
static esp_err_t ptp_impl(const robot_ik_target_t *p0,
                          const robot_ik_target_t *target, double T,
                          bool check_only)
{
  if (p0 != NULL && (!isfinite(p0->x) || !isfinite(p0->y) ||
                     !isfinite(p0->z) || !isfinite(p0->phi)))
  {
    printf("[TRAJ] Diem dau co gia tri khong hop le\n");
    return ESP_ERR_INVALID_ARG;
  }

  if (target == NULL || !isfinite(target->x) || !isfinite(target->y) ||
      !isfinite(target->z) || !isfinite(target->phi) || !isfinite(T) ||
      T < 0.1)
  {
    printf("[TRAJ] Tham so sai (T >= 0.1 s)\n");
    return ESP_ERR_INVALID_ARG;
  }

  esp_err_t err = prepare(&s_te.start);

  if (err != ESP_OK)
  {
    return err;
  }

  const robot_ik_target_t *from = &s_te.start.pose;

  if (p0 != NULL)
  {
    const robot_ik_target_t *a = &s_te.start.pose;
    double dxy = sqrt((a->x - p0->x) * (a->x - p0->x) +
                      (a->y - p0->y) * (a->y - p0->y));
    double dz = fabs(a->z - p0->z);
    double dphi = fabs(a->phi - p0->phi);

    if (dxy > TE_START_TOL_MM || dz > TE_START_TOL_MM ||
        dphi > TE_START_TOL_DEG)
    {
      printf("[TRAJ] Robot KHONG o diem dau (%.2f %.2f %.2f %.2f): lech xy=%.2f "
             "mm, z=%.2f mm, phi=%.2f do (cho phep %.1f mm / %.1f do). Dua "
             "robot ve diem dau (lenh K) roi chay lai.\n",
             p0->x, p0->y, p0->z, p0->phi, dxy, dz, dphi, TE_START_TOL_MM,
             TE_START_TOL_DEG);
      s_te.busy = false;
      return ESP_ERR_INVALID_STATE;
    }

    from = p0; // quy dao tinh tu diem nguoi dung nhap (giong bieu do)
  }

  traj_plan_t plan;

  err = traj_plan_p2p(&s_te.cfg.traj, from, target, &s_te.start.q_hand, T,
                      &plan);

  if (err != ESP_OK)
  {
    printf("[TRAJ] Khong lap duoc quy dao toi (%.2f %.2f %.2f %.2f): %s "
           "(ngoai vung / gioi han khop / vung chet)\n",
           target->x, target->y, target->z, target->phi, esp_err_to_name(err));
    s_te.busy = false;
    return err;
  }

  printf("[TRAJ] Khop dau  : q1=%.2f q2=%.2f q3=%.2f q4=%.2f\n",
         plan.q_start.q1, plan.q_start.q2, plan.q_start.q3, plan.q_start.q4);
  printf("[TRAJ] Khop dich : q1=%.2f q2=%.2f q3=%.2f q4=%.2f%s\n",
         plan.q_end.q1, plan.q_end.q2, plan.q_end.q3, plan.q_end.q4,
         plan.use_mid ? " (qua q_mid, dung giua duong)" : "");

  err = add_plan(&plan);

  if (err != ESP_OK)
  {
    s_te.busy = false;
    return err;
  }

  return finish_and_run(check_only);
}

esp_err_t traj_exec_ptp(const robot_ik_target_t *target, double T,
                        bool check_only)
{
  return ptp_impl(NULL, target, T, check_only);
}

esp_err_t traj_exec_ptp2(const robot_ik_target_t *p0,
                         const robot_ik_target_t *target, double T,
                         bool check_only)
{
  if (p0 == NULL)
  {
    return ESP_ERR_INVALID_ARG;
  }

  return ptp_impl(p0, target, T, check_only);
}

esp_err_t traj_exec_seq(const robot_ik_target_t *pts, int n, double z_safe,
                        double t_z, double t_xy, bool check_only)
{
  if (pts == NULL || n < 1 || n > TRAJ_SEQ_MAX_POINTS - 1 ||
      !isfinite(z_safe) || !isfinite(t_z) || !isfinite(t_xy) || t_z < 0.1 ||
      t_xy < 0.1)
  {
    printf("[TRAJ] Tham so sai (1~%d diem, t_z, t_xy >= 0.1 s)\n",
           TRAJ_SEQ_MAX_POINTS - 1);
    return ESP_ERR_INVALID_ARG;
  }

  esp_err_t err = prepare(&s_te.start);

  if (err != ESP_OK)
  {
    return err;
  }

  double z_max = s_te.start.pose.z;

  for (int i = 0; i < n; i++)
  {
    if (pts[i].z > z_max)
    {
      z_max = pts[i].z;
    }
  }

  if (z_safe < z_max - 1e-6)
  {
    printf("[TRAJ] z_safe=%.2f phai >= z cao nhat cua vi tri hien tai va cac "
           "diem (%.2f), neu khong tay se HA xuong thay vi nang len\n",
           z_safe, z_max);
    s_te.busy = false;
    return ESP_ERR_INVALID_ARG;
  }

  err = traj_seq_init(&s_seq, &s_te.cfg.traj, &s_te.start.pose, z_safe, t_z,
                      t_xy);

  for (int i = 0; i < n && err == ESP_OK; i++)
  {
    err = traj_seq_add_point(&s_seq, &pts[i]);
  }

  if (err == ESP_OK)
  {
    err = traj_seq_plan(&s_seq, &s_te.start.q_hand);
  }

  if (err != ESP_OK)
  {
    printf("[TRAJ] Khong lap duoc chuoi diem: %s (chang loi so %d: ngoai vung "
           "/ gioi han khop / vung chet)\n",
           esp_err_to_name(err), s_seq.fail_index + 1);
    s_te.busy = false;
    return err;
  }

  int n_stages = 3 * (s_seq.num_pts - 1);

  for (int i = 0; i < n_stages; i++)
  {
    err = add_plan(&s_seq.stages[i]);

    if (err != ESP_OK)
    {
      s_te.busy = false;
      return err;
    }
  }

  return finish_and_run(check_only);
}
