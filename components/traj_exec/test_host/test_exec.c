/*
 * Test traj_exec tren PC: driver gia lap chay theo thoi gian AO.
 *
 *   - Driver gia lap: profile hinh thang (tang toc ta, toc do v), quang duong
 *     d: T = d/v + ta. Tu choi (0x81) khi toc do > Axis Max Speed hoac ta vuot
 *     gioi han theo toc do (manual: ta_max ~ 0.0358 ms * toc do).
 *   - Moi giao dich RS485 ton thoi gian ao (doc 2 ms, 0x80 5 ms ...), vTaskDelay
 *     tang dong ho ao, nen kiem tra duoc T do duoc va do lech giua cac truc.
 *   - xTaskCreate chay ham ngay (dong bo). Cac tinh huong loi/abort duoc chen
 *     bang "hook" goi moi lan vTaskDelay.
 */

#include <math.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ezservo_protocol.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "robot_fk.h"
#include "robot_ik.h"
#include "traj_exec.h"

/* ------------------------------------------------------------------ */
/* Khung test                                                         */
/* ------------------------------------------------------------------ */

static int g_checks = 0;
static int g_fails = 0;

#define CHECK(cond, ...)                                                       \
  do {                                                                         \
    g_checks++;                                                                \
    if (!(cond)) {                                                             \
      g_fails++;                                                               \
      printf("    FAIL [%s:%d] ", __FILE__, __LINE__);                         \
      printf(__VA_ARGS__);                                                     \
      printf("\n");                                                            \
    }                                                                          \
  } while (0)

/* ------------------------------------------------------------------ */
/* Dong ho ao + FreeRTOS gia                                          */
/* ------------------------------------------------------------------ */

static int64_t g_now_us = 0;
static void (*g_hook)(int64_t now_us) = NULL;

int64_t esp_timer_get_time(void) { return g_now_us; }

void vTaskDelay(TickType_t ticks)
{
  g_now_us += (int64_t)ticks * 10000;

  if (g_hook != NULL)
  {
    g_hook(g_now_us);
  }
}

BaseType_t xTaskCreate(void (*fn)(void *), const char *name, uint32_t stack,
                       void *arg, unsigned prio, TaskHandle_t *handle)
{
  (void)name; (void)stack; (void)prio; (void)handle;
  fn(arg);
  return pdPASS;
}

void vTaskDelete(TaskHandle_t h) { (void)h; }

const char *esp_err_to_name(esp_err_t e)
{
  switch (e)
  {
  case ESP_OK: return "ESP_OK";
  case ESP_FAIL: return "ESP_FAIL";
  case ESP_ERR_INVALID_ARG: return "INVALID_ARG";
  case ESP_ERR_INVALID_STATE: return "INVALID_STATE";
  case ESP_ERR_NOT_FOUND: return "NOT_FOUND";
  case ESP_ERR_TIMEOUT: return "TIMEOUT";
  default: return "ERR";
  }
}

/* ------------------------------------------------------------------ */
/* Driver gia lap                                                     */
/* ------------------------------------------------------------------ */

typedef struct {
  bool servo_on;
  uint32_t extra_flags;
  double pos;            // vi tri khi dung
  bool moving;
  double p0, target, v, ta;
  int64_t t0;
  double t_total;
  int32_t vmax_param, acc_param, dec_param;
  int comm_fail;         // >0: so lan doc trang thai bi loi, <0: loi mai
  int stop_short;        // dung truoc dich bay nhieu pulse (gia lap ket)
  bool reject_ex;        // tu choi 0x80 (driver cu)
} ax_t;

static ax_t ax[5];
static uint8_t g_last_status = 0;
static int g_stop_count = 0;
static int g_cmd_count = 0;

typedef struct {
  int id;
  int64_t t_cmd;
  int64_t t_finish;
  uint32_t speed;
  uint32_t acc_ms;
} cmdlog_t;

static cmdlog_t g_log[256];
static int g_nlog = 0;

static void bus(int64_t us) { g_now_us += us; }

static void ax_profile(const ax_t *a, double *t_total)
{
  double d = fabs(a->target - a->p0);
  double acc = a->v / a->ta;

  if (d >= a->v * a->ta)
  {
    *t_total = d / a->v + a->ta;
  }
  else
  {
    *t_total = 2.0 * sqrt(d * acc) / acc;
  }
}

static double ax_pos_at(const ax_t *a, double tau)
{
  double d = fabs(a->target - a->p0);
  double dir = (a->target >= a->p0) ? 1.0 : -1.0;
  double acc = a->v / a->ta;
  double s;

  if (d >= a->v * a->ta)
  {
    double tt = d / a->v + a->ta;

    if (tau <= 0) s = 0;
    else if (tau < a->ta) s = 0.5 * acc * tau * tau;
    else if (tau < tt - a->ta) s = 0.5 * acc * a->ta * a->ta + a->v * (tau - a->ta);
    else if (tau < tt) s = d - 0.5 * acc * (tt - tau) * (tt - tau);
    else s = d;
  }
  else
  {
    double th = sqrt(d * acc) / acc;
    double tt = 2.0 * th;

    if (tau <= 0) s = 0;
    else if (tau < th) s = 0.5 * acc * tau * tau;
    else if (tau < tt) s = d - 0.5 * acc * (tt - tau) * (tt - tau);
    else s = d;
  }

  return a->p0 + dir * s;
}

static void ax_update(ax_t *a)
{
  if (!a->moving)
  {
    return;
  }

  double tau = (double)(g_now_us - a->t0) / 1e6;

  if (tau >= a->t_total)
  {
    double dir = (a->target >= a->p0) ? 1.0 : -1.0;
    a->pos = a->target - dir * a->stop_short;
    a->moving = false;
  }
}

static double ax_now_pos(ax_t *a)
{
  ax_update(a);

  if (!a->moving)
  {
    return a->pos;
  }

  return ax_pos_at(a, (double)(g_now_us - a->t0) / 1e6);
}

uint8_t ezservo_last_status(void) { return g_last_status; }

esp_err_t ezservo_get_axis_status(uint8_t id, uint32_t *st, uint32_t timeout)
{
  (void)timeout;
  bus(2000);
  ax_t *a = &ax[id];

  if (a->comm_fail != 0)
  {
    if (a->comm_fail > 0) a->comm_fail--;
    return ESP_ERR_TIMEOUT;
  }

  ax_update(a);
  *st = a->extra_flags | (a->servo_on ? EZSERVO_FLAG_SERVO_ON : 0) |
        (a->moving ? EZSERVO_FLAG_MOTIONING : 0);
  return ESP_OK;
}

esp_err_t ezservo_get_actual_pos(uint8_t id, int32_t *pos, uint32_t timeout)
{
  (void)timeout;
  bus(2000);
  *pos = (int32_t)lround(ax_now_pos(&ax[id]));
  return ESP_OK;
}

esp_err_t ezservo_get_parameter(uint8_t id, uint8_t no, int32_t *v,
                                uint32_t timeout)
{
  (void)timeout;
  bus(2000);

  switch (no)
  {
  case 1: *v = ax[id].vmax_param; return ESP_OK;
  case 3: *v = ax[id].acc_param; return ESP_OK;
  case 4: *v = ax[id].dec_param; return ESP_OK;
  default: return ESP_FAIL;
  }
}

static esp_err_t fake_move(uint8_t id, int32_t target, uint32_t speed,
                           double acc_ms, bool is_ex)
{
  bus(is_ex ? 5000 : 3000);
  ax_t *a = &ax[id];
  ax_update(a);
  g_last_status = 0;

  if ((is_ex && a->reject_ex) || !a->servo_on || a->moving)
  {
    g_last_status = 0x85;
    return ESP_FAIL;
  }

  /* Gioi han manual: ta_max ~ 0.0358 ms/pps * toc do; toc do <= Axis Max */
  if (speed == 0 || (int32_t)speed > a->vmax_param ||
      acc_ms > 0.0358 * speed + 1.0 || labs((long)target) > 134217727)
  {
    g_last_status = 0x81;
    return ESP_FAIL;
  }

  a->p0 = ax_now_pos(a);
  a->target = target;
  a->v = speed;
  a->ta = acc_ms / 1000.0;
  a->t0 = g_now_us;
  ax_profile(a, &a->t_total);
  a->moving = true;
  a->pos = a->p0;

  g_cmd_count++;
  g_log[g_nlog++] = (cmdlog_t){.id = id,
                               .t_cmd = g_now_us,
                               .t_finish = g_now_us + (int64_t)(a->t_total * 1e6),
                               .speed = speed,
                               .acc_ms = (uint32_t)acc_ms};
  return ESP_OK;
}

esp_err_t ezservo_move_abs_pos_ex(uint8_t id, int32_t pos, uint32_t speed,
                                  uint16_t acc, uint16_t dec, uint32_t timeout)
{
  (void)timeout;

  if (acc != dec || acc < 1 || acc > 9999)
  {
    return ESP_ERR_INVALID_ARG;
  }

  return fake_move(id, pos, speed, acc, true);
}

esp_err_t ezservo_move_abs_pos(uint8_t id, int32_t pos, uint32_t speed,
                               uint32_t timeout)
{
  (void)timeout;
  return fake_move(id, pos, speed, ax[id].acc_param, false);
}

esp_err_t ezservo_move_stop(uint8_t id, uint32_t timeout)
{
  (void)timeout;
  bus(2000);
  ax_t *a = &ax[id];

  if (a->moving)
  {
    a->pos = ax_now_pos(a);
    a->moving = false;
  }

  g_stop_count++;
  return ESP_OK;
}

esp_err_t ezservo_emergency_stop(uint8_t id, uint32_t timeout)
{
  return ezservo_move_stop(id, timeout);
}

/* ------------------------------------------------------------------ */
/* Cau hinh giong main.c                                              */
/* ------------------------------------------------------------------ */

static const double GEAR[4] = {120, 19.8, 2.5, 4.5};
static const double SIGN[4] = {-1, -1, 1, 1};
static const robot_ik_config_t GEOM = {274.0, 210.0, 175.0, 47.0, 76.0};

static robot_joint_state_t g_pub = {0};
static int g_pub_count = 0;

static void on_joint(const robot_joint_state_t *s)
{
  g_pub = *s;
  g_pub_count++;
}

/* Cong thuc doi khop (tay) <-> pulse viet LAI doc lap voi traj_exec.c */
static void t_hand_to_pulse(const robot_joint_state_t *h, double p[4])
{
  double s1 = SIGN[0] * h->q1;
  double s2 = SIGN[1] * h->q2;
  double drive[4] = {s1, s1 + s2, h->q3, h->q4};

  for (int i = 0; i < 4; i++)
  {
    double deg = (i == 2) ? drive[i] / 20.0 * GEAR[2] * 360.0 : drive[i] * GEAR[i];
    p[i] = deg / 360.0 * 10000.0;
  }
}

static robot_joint_state_t t_pulse_to_hand(const int32_t p[4])
{
  double d[4];

  for (int i = 0; i < 4; i++)
  {
    double deg = p[i] / 10000.0 * 360.0;
    d[i] = (i == 2) ? deg / 360.0 / GEAR[2] * 20.0 : deg / GEAR[i];
  }

  robot_joint_state_t h;
  h.q1 = d[0] * SIGN[0];
  h.q2 = (d[1] - d[0]) * SIGN[1];
  h.q3 = d[2];
  h.q4 = d[3];
  return h;
}

static void fk_pose(const robot_joint_state_t *h, double *x, double *y, double *z)
{
  robot_fk_config_t fk = {GEOM.l0, GEOM.l1, GEOM.l2, GEOM.l3, GEOM.k};
  robot_fk_result_t r;
  robot_fk_calculate(&fk, h, &r);
  *x = r.position.x;
  *y = r.position.y;
  *z = r.position.z;
}

static void reset_world(const robot_joint_state_t *start_hand)
{
  memset(ax, 0, sizeof(ax));
  memset(g_log, 0, sizeof(g_log));
  g_nlog = 0;
  g_cmd_count = 0;
  g_stop_count = 0;
  g_last_status = 0;
  g_hook = NULL;
  g_now_us = 1000000;
  g_pub_count = 0;

  double p[4] = {0};

  if (start_hand != NULL)
  {
    t_hand_to_pulse(start_hand, p);
  }

  for (int id = 1; id <= 4; id++)
  {
    ax[id].servo_on = true;
    ax[id].pos = round(p[id - 1]);
    ax[id].vmax_param = 500000;
    ax[id].acc_param = 100;
    ax[id].dec_param = 100;
  }

  traj_exec_cfg_t cfg = {0};

  for (int i = 0; i < 4; i++)
  {
    cfg.ids[i] = (uint8_t)(i + 1);
    cfg.gear[i] = GEAR[i];
    cfg.sign[i] = SIGN[i];
  }

  cfg.pulse_per_rev = 10000;
  cfg.q3_mm_per_rev = 20.0;
  cfg.max_speed_pps = 500000;
  cfg.max_pulse = 134217727;
  cfg.timeout_ms = 200;
  cfg.on_joint = on_joint;
  traj_config_init(&cfg.traj, &GEOM);
  traj_exec_init(&cfg);
  traj_exec_set_use_ex(true);
}

static void final_pose(double *x, double *y, double *z, double *phi)
{
  int32_t p[4];

  for (int i = 0; i < 4; i++)
  {
    p[i] = (int32_t)lround(ax[i + 1].pos);
  }

  robot_joint_state_t h = t_pulse_to_hand(p);
  fk_pose(&h, x, y, z);
  *phi = h.q1 + h.q2 + h.q4;
}

/* Gom log lenh thanh cac "move" theo thoi gian */
typedef struct {
  int first, last;           // chi so trong g_log
  int64_t t_first_cmd;
  int64_t t_max_finish, t_min_finish;
} move_info_t;

static int group_moves(move_info_t *out, int max)
{
  int n = 0;

  for (int i = 0; i < g_nlog; i++)
  {
    /* Lenh cua doan moi chi duoc gui SAU khi doan truoc da xong */
    if (n == 0 || g_log[i].t_cmd >= out[n - 1].t_max_finish)
    {
      if (n >= max) break;
      out[n] = (move_info_t){.first = i, .last = i, .t_first_cmd = g_log[i].t_cmd,
                             .t_max_finish = g_log[i].t_finish,
                             .t_min_finish = g_log[i].t_finish};
      n++;
    }
    else
    {
      move_info_t *m = &out[n - 1];
      m->last = i;

      if (g_log[i].t_finish > m->t_max_finish) m->t_max_finish = g_log[i].t_finish;
      if (g_log[i].t_finish < m->t_min_finish) m->t_min_finish = g_log[i].t_finish;
    }
  }

  return n;
}

/* ------------------------------------------------------------------ */
/* Cac nhom test                                                      */
/* ------------------------------------------------------------------ */

static void test_profile(void)
{
  printf("[1] traj_exec_calc_profile / min_time\n");
  traj_exec_profile_t p;

  /* d = 100000 pulse (q3 80 mm), T = 1.5 s: ta = T/4 = 375 ms */
  CHECK(traj_exec_calc_profile(100000, 1.5, 500000, 0, &p) == ESP_OK, "calc");
  CHECK(p.acc_ms == 375, "ta=%u", (unsigned)p.acc_ms);
  CHECK(p.speed_pps == (uint32_t)lround(100000 / 1.125), "v=%u", (unsigned)p.speed_pps);
  CHECK(!p.over_limit, "khong vuot");

  /* Truc di it: ta bi giam theo gioi han cua driver */
  CHECK(traj_exec_calc_profile(3000, 1.5, 500000, 0, &p) == ESP_OK, "calc2");
  CHECK(p.acc_ms < 375 && p.acc_ms >= 1, "ta giam: %u", (unsigned)p.acc_ms);
  CHECK(p.acc_ms <= 0.0355 * p.speed_pps, "ta %u <= 0.0355*v %u", (unsigned)p.acc_ms, (unsigned)p.speed_pps);
  /* Thoi gian tong = d/v + ta phai xap xi T */
  double t_est = 3000.0 / p.speed_pps + p.acc_ms / 1000.0;
  CHECK(fabs(t_est - 1.5) < 0.01, "T uoc tinh %.4f", t_est);

  /* Vuot toc do */
  CHECK(traj_exec_calc_profile(400000, 0.5, 500000, 0, &p) == ESP_OK, "calc3");
  CHECK(p.over_limit, "400000 pulse / 0.5 s vuot 500000 pps (v=%u)", (unsigned)p.speed_pps);
  double tmin = traj_exec_min_time(400000, 500000);
  CHECK(fabs(tmin - 400000.0 / 375000.0) < 1e-9, "tmin=%.4f", tmin);
  CHECK(traj_exec_calc_profile(400000, tmin * 1.001, 500000, 0, &p) == ESP_OK &&
            !p.over_limit,
        "T >= tmin thi khong vuot");

  /* Che do co dinh ta (0x34) */
  CHECK(traj_exec_calc_profile(50000, 2.0, 500000, 100, &p) == ESP_OK &&
            p.acc_ms == 100 && p.speed_pps == (uint32_t)lround(50000 / 1.9),
        "fixed ta");
  CHECK(traj_exec_calc_profile(50000, 0.15, 500000, 100, &p) == ESP_ERR_INVALID_ARG,
        "ta > T/2 bi tu choi");

  /* Tham so xau */
  CHECK(traj_exec_calc_profile(1000, 0.0, 500000, 0, &p) == ESP_ERR_INVALID_ARG, "T=0");
  CHECK(traj_exec_calc_profile(-1, 1.0, 500000, 0, &p) == ESP_ERR_INVALID_ARG, "d<0");
  CHECK(traj_exec_calc_profile(1000, 1.0, 500000, 0, NULL) == ESP_ERR_INVALID_ARG, "NULL");

  /* Moi ket qua phai thoa rang buoc cua driver gia lap voi nhieu d, T */
  int bad = 0;

  for (double d = 5; d < 450000; d *= 1.7)
  {
    for (double T = 0.3; T < 20; T *= 1.9)
    {
      if (traj_exec_calc_profile(d, T, 500000, 0, &p) != ESP_OK) { bad++; continue; }
      if (p.acc_ms > 0.0358 * p.speed_pps + 1.0 && p.acc_ms > 1) bad++;
      if (p.acc_ms > T * 500.0 + 1e-9) bad++;   // ta <= T/2
    }
  }

  CHECK(bad == 0, "%d to hop (d,T) vi pham rang buoc", bad);
}

static void test_ptp_home(void)
{
  printf("[2] PTP tu Home: 4 truc cung toi dich dung T, doi dau/ty so truyen\n");
  robot_joint_state_t zero = {0, 0, 0, 0};
  reset_world(&zero);

  /* Dich tao tu khop biet truoc: q1=10, q2=20, q3=-50, q4=5 (tay) */
  robot_joint_state_t goal = {10, 20, -50, 5};
  double gx, gy, gz;
  fk_pose(&goal, &gx, &gy, &gz);
  robot_ik_target_t tgt = {gx, gy, gz, 10 + 20 + 5};

  esp_err_t err = traj_exec_ptp(&tgt, 4.0, false);
  CHECK(err == ESP_OK, "ptp err=%d", err);
  CHECK(!traj_exec_busy(), "task da xong");
  CHECK(traj_exec_state() == TRAJ_EXEC_DONE, "state=%d msg=%s",
        traj_exec_state(), traj_exec_last_message());

  /* So cung cac pulse tinh tay:
   * ID1: -10 deg * 120 = -1200 deg -> -33333.3
   * ID2: (-10 + -20) * 19.8 = -594 deg -> -16500
   * ID3: -50 mm / 20 * 2.5 * 360 = -2250 deg -> -62500
   * ID4: 5 * 4.5 = 22.5 deg -> 625 */
  CHECK(labs((long)lround(ax[1].pos) - (-33333)) <= 2, "ID1=%.0f", ax[1].pos);
  CHECK(labs((long)lround(ax[2].pos) - (-16500)) <= 2, "ID2=%.0f", ax[2].pos);
  CHECK(labs((long)lround(ax[3].pos) - (-62500)) <= 2, "ID3=%.0f", ax[3].pos);
  CHECK(labs((long)lround(ax[4].pos) - 625) <= 2, "ID4=%.0f", ax[4].pos);

  double x, y, z, phi;
  final_pose(&x, &y, &z, &phi);
  CHECK(fabs(x - gx) < 0.05 && fabs(y - gy) < 0.05 && fabs(z - gz) < 0.05 &&
            fabs(phi - 35.0) < 0.05,
        "FK(final)=(%.3f %.3f %.3f %.3f) dich (%.3f %.3f %.3f 35)", x, y, z, phi,
        gx, gy, gz);

  move_info_t mv[8];
  int n = group_moves(mv, 8);
  CHECK(n == 1, "1 doan, co %d", n);

  if (n >= 1)
  {
    double dur = (double)(mv[0].t_max_finish - mv[0].t_first_cmd) / 1e6;
    double skew = (double)(mv[0].t_max_finish - mv[0].t_min_finish) / 1e6;
    CHECK(fabs(dur - 4.0) < 0.03, "T that = %.4f s (can 4.000)", dur);
    CHECK(skew < 0.012, "lech giua cac truc = %.1f ms", skew * 1000.0);
    printf("    T that = %.4f s, lech cac truc = %.1f ms, %d lenh\n", dur,
           skew * 1000.0, mv[0].last - mv[0].first + 1);

    for (int i = mv[0].first; i <= mv[0].last; i++)
    {
      CHECK(g_log[i].speed <= 500000, "toc do ID%d=%u", g_log[i].id,
            (unsigned)g_log[i].speed);
    }
  }

  CHECK(g_pub_count >= 2, "on_joint duoc goi (%d)", g_pub_count);
  /* on_joint nhan quy uoc SERVO: q1,q2 = -tay */
  CHECK(fabs(g_pub.q1 - (-10.0)) < 0.02 && fabs(g_pub.q2 - (-20.0)) < 0.05 &&
            fabs(g_pub.q3 - (-50.0)) < 0.02 && fabs(g_pub.q4 - 5.0) < 0.05,
        "s_joint=(%.3f %.3f %.3f %.3f)", g_pub.q1, g_pub.q2, g_pub.q3, g_pub.q4);
}

static void test_check_and_limits(void)
{
  printf("[3] Che do C, T qua ngan, toc do toi da driver\n");
  robot_joint_state_t zero = {0, 0, 0, 0};
  robot_joint_state_t goal = {10, 20, -50, 5};
  double gx, gy, gz;
  fk_pose(&goal, &gx, &gy, &gz);
  robot_ik_target_t tgt = {gx, gy, gz, 35};

  reset_world(&zero);
  CHECK(traj_exec_ptp(&tgt, 4.0, true) == ESP_OK, "check_only dat");
  CHECK(g_cmd_count == 0 && !traj_exec_busy(), "check_only khong gui lenh");

  /* q3 di 50 mm = 62500 pulse; T = 0.1 s -> 833k pps > 500k */
  reset_world(&zero);
  CHECK(traj_exec_ptp(&tgt, 0.1, false) == ESP_ERR_INVALID_ARG, "T 0.1 s bi tu choi");
  CHECK(g_cmd_count == 0 && g_stop_count == 0, "khong co truc nao chay");
  CHECK(!traj_exec_busy(), "khong ket busy");

  /* Axis Max Speed trong driver thap hon -> tu choi du T binh thuong */
  reset_world(&zero);
  ax[3].vmax_param = 15000;
  CHECK(traj_exec_ptp(&tgt, 4.0, false) == ESP_ERR_INVALID_ARG,
        "vmax driver 15000 pps bi tu choi (q3 can ~17.9k)");
  CHECK(g_cmd_count == 0, "khong gui lenh");

  /* Tham so sai */
  reset_world(&zero);
  CHECK(traj_exec_ptp(&tgt, 0.0, false) == ESP_ERR_INVALID_ARG, "T=0");
  CHECK(traj_exec_ptp(&tgt, NAN, false) == ESP_ERR_INVALID_ARG, "T=NaN");
  robot_ik_target_t bad = {NAN, 0, 0, 0};
  CHECK(traj_exec_ptp(&bad, 3.0, false) == ESP_ERR_INVALID_ARG, "x=NaN");
  robot_ik_target_t far = {900, 0, 100, 0};
  CHECK(traj_exec_ptp(&far, 3.0, false) != ESP_OK, "ngoai tam voi");
  CHECK(!traj_exec_busy() && g_cmd_count == 0, "khong chay");
}

static void test_not_ready(void)
{
  printf("[4] Servo chua san sang: OFF / alarm / limit / dang chay / mat giao tiep\n");
  robot_joint_state_t zero = {0, 0, 0, 0};
  robot_ik_target_t tgt = {300, 100, 80, 0};

  reset_world(&zero);
  ax[2].servo_on = false;
  CHECK(traj_exec_ptp(&tgt, 4.0, false) == ESP_ERR_INVALID_STATE, "servo OFF");
  CHECK(g_cmd_count == 0 && !traj_exec_busy(), "khong chay");

  reset_world(&zero);
  ax[1].extra_flags = EZSERVO_FLAG_ERROR_ALL;
  CHECK(traj_exec_ptp(&tgt, 4.0, false) == ESP_ERR_INVALID_STATE, "alarm");

  reset_world(&zero);
  ax[3].extra_flags = EZSERVO_FLAG_HW_NEG_LIMIT;
  CHECK(traj_exec_ptp(&tgt, 4.0, false) == ESP_ERR_INVALID_STATE, "limit");

  reset_world(&zero);
  ax[4].extra_flags = EZSERVO_FLAG_EMG_STOP;
  CHECK(traj_exec_ptp(&tgt, 4.0, false) == ESP_ERR_INVALID_STATE, "e-stop");

  reset_world(&zero);
  ax[4].comm_fail = -1;
  CHECK(traj_exec_ptp(&tgt, 4.0, false) == ESP_ERR_INVALID_STATE, "mat giao tiep luc doc");
  CHECK(g_cmd_count == 0 && !traj_exec_busy(), "khong chay");
}

/* ---- hook cho test loi giua chung ---- */
static int64_t g_hook_at = 0;
static int g_hook_axis = 0;
static int g_hook_mode = 0;
static esp_err_t g_busy_probe = ESP_OK;
static bool g_busy_seen = false;
static bool g_hook_fired = false;

static void hook_fault(int64_t now)
{
  if (!g_busy_seen)
  {
    g_busy_seen = true;
    robot_ik_target_t t = {300, 100, 80, 0};
    g_busy_probe = traj_exec_ptp(&t, 3.0, false); /* dang chay -> phai bi tu choi */
    CHECK(traj_exec_busy(), "dang busy trong luc chay");
  }

  if (g_hook_fired || now < g_hook_at)
  {
    return;
  }

  g_hook_fired = true;

  switch (g_hook_mode)
  {
  case 1: traj_exec_abort(); break;
  case 2: ax[g_hook_axis].extra_flags |= EZSERVO_FLAG_ERROR_ALL; break;
  case 3: ax[g_hook_axis].comm_fail = -1; break;
  case 4: ax[g_hook_axis].extra_flags |= EZSERVO_FLAG_HW_POS_LIMIT; break;
  default: break;
  }
}

static void run_fault(int mode, int axis, double t_after_start,
                      traj_exec_state_t expect_state, const char *needle)
{
  robot_joint_state_t zero = {0, 0, 0, 0};
  robot_ik_target_t tgt = {300, 100, 80, 0};

  reset_world(&zero);
  g_hook_mode = mode;
  g_hook_axis = axis;
  g_hook_fired = false;
  g_busy_seen = false;
  g_busy_probe = ESP_OK;
  g_hook_at = g_now_us + (int64_t)(t_after_start * 1e6);
  g_hook = hook_fault;

  CHECK(traj_exec_ptp(&tgt, 6.0, false) == ESP_OK, "bat dau chay");
  CHECK(g_busy_probe == ESP_ERR_INVALID_STATE, "PTP thu 2 khi dang chay bi tu choi (%d)", g_busy_probe);
  CHECK(!traj_exec_busy(), "task ket thuc");
  CHECK(traj_exec_state() == expect_state, "state=%d (can %d) msg=%s",
        traj_exec_state(), expect_state, traj_exec_last_message());
  CHECK(strstr(traj_exec_last_message(), needle) != NULL, "msg='%s' can '%s'",
        traj_exec_last_message(), needle);

  for (int id = 1; id <= 4; id++)
  {
    CHECK(!ax[id].moving, "ID%d da dung", id);
  }

  CHECK(g_stop_count >= 4, "da gui lenh dung (%d)", g_stop_count);
  CHECK(g_pub_count >= 1, "van cap nhat vi tri thuc (on_joint)");

  /* Khong gui chang moi sau khi loi */
  int cmds = g_cmd_count;
  g_now_us += 10000000;
  CHECK(g_cmd_count == cmds, "khong co lenh moi sau loi");
}

static void test_faults(void)
{
  printf("[5] Loi giua chung: abort, alarm, limit, mat giao tiep\n");
  run_fault(1, 0, 2.0, TRAJ_EXEC_ABORTED, "dung");
  run_fault(2, 2, 2.0, TRAJ_EXEC_FAILED, "ALARM");
  run_fault(4, 3, 2.0, TRAJ_EXEC_FAILED, "Limit");
  run_fault(3, 4, 2.0, TRAJ_EXEC_FAILED, "giao tiep");
}

static void test_driver_reject_and_fallback(void)
{
  printf("[6] Driver tu choi 0x80 va che do du phong 0x34 (TEX 0)\n");
  robot_joint_state_t zero = {0, 0, 0, 0};
  robot_ik_target_t tgt = {300, 100, 80, 0};

  reset_world(&zero);
  ax[3].reject_ex = true; /* truc dau tien co lenh bi tu choi */
  ax[1].reject_ex = true;
  ax[2].reject_ex = true;
  ax[4].reject_ex = true;
  CHECK(traj_exec_ptp(&tgt, 5.0, false) == ESP_OK, "task chay");
  CHECK(traj_exec_state() == TRAJ_EXEC_FAILED, "state=%d", traj_exec_state());
  CHECK(strstr(traj_exec_last_message(), "0x85") != NULL, "msg='%s'", traj_exec_last_message());
  CHECK(g_cmd_count == 0 && g_stop_count >= 4, "khong truc nao chay, da stop");

  /* Acc Time mac dinh 100 ms qua lon cho truc q4 (~1.4k pps, toi da ~50 ms) */
  reset_world(&zero);
  traj_exec_set_use_ex(false);
  CHECK(traj_exec_ptp(&tgt, 5.0, false) == ESP_ERR_INVALID_ARG,
        "Acc 100 ms qua lon cho truc cham bi bao truoc khi chay");
  CHECK(g_cmd_count == 0 && !traj_exec_busy(), "khong chay");

  reset_world(&zero);
  traj_exec_set_use_ex(false);
  for (int id = 1; id <= 4; id++) { ax[id].acc_param = 20; ax[id].dec_param = 20; }
  CHECK(traj_exec_ptp(&tgt, 5.0, false) == ESP_OK, "task chay (0x34)");
  CHECK(traj_exec_state() == TRAJ_EXEC_DONE, "state=%d msg=%s", traj_exec_state(),
        traj_exec_last_message());

  move_info_t mv[4];
  int n = group_moves(mv, 4);
  CHECK(n == 1, "1 doan (%d)", n);

  if (n >= 1)
  {
    double dur = (double)(mv[0].t_max_finish - mv[0].t_first_cmd) / 1e6;
    CHECK(fabs(dur - 5.0) < 0.05, "T that (0x34, ta=20ms) = %.4f", dur);

    for (int i = mv[0].first; i <= mv[0].last; i++)
    {
      CHECK(g_log[i].acc_ms == 20, "dung Acc Time cua driver");
    }
  }

  /* Acc Time driver qua lon so voi T */
  reset_world(&zero);
  traj_exec_set_use_ex(false);
  for (int id = 1; id <= 4; id++) { ax[id].acc_param = 3000; ax[id].dec_param = 3000; }
  CHECK(traj_exec_ptp(&tgt, 4.0, false) == ESP_ERR_INVALID_ARG, "Acc 3000 ms > T/2 bi tu choi");
  CHECK(g_cmd_count == 0, "khong chay");
}

static void test_arrival(void)
{
  printf("[7] Phat hien khong den dich\n");
  robot_joint_state_t zero = {0, 0, 0, 0};
  robot_ik_target_t tgt = {300, 100, 80, 0};

  reset_world(&zero);
  ax[3].stop_short = 500; /* truc 3 ket, dung truoc dich 500 pulse */
  CHECK(traj_exec_ptp(&tgt, 4.0, false) == ESP_OK, "task chay");
  CHECK(traj_exec_state() == TRAJ_EXEC_FAILED, "state=%d", traj_exec_state());
  CHECK(strstr(traj_exec_last_message(), "chua den dich") != NULL, "msg='%s'",
        traj_exec_last_message());
}

static void test_seq(void)
{
  printf("[8] SEQ: nang Z - di ngang - ha Z, nhieu diem, dung o moi diem\n");
  robot_joint_state_t zero = {0, 0, 0, 0};
  reset_world(&zero);

  double x0, y0, z0;
  fk_pose(&zero, &x0, &y0, &z0);
  printf("    Home: x=%.2f y=%.2f z=%.2f\n", x0, y0, z0);

  robot_ik_target_t pts[2] = {{300, 100, z0 - 30, 0}, {250, -150, z0 - 60, 0}};
  double tz = 1.0, txy = 3.0;

  /* z_safe thap hon z cua diem -> tu choi */
  CHECK(traj_exec_seq(pts, 2, z0 - 100, tz, txy, false) == ESP_ERR_INVALID_ARG,
        "z_safe qua thap bi tu choi");
  CHECK(!traj_exec_busy() && g_cmd_count == 0, "khong chay");

  CHECK(traj_exec_seq(pts, 2, z0, tz, txy, false) == ESP_OK, "seq chay");
  CHECK(traj_exec_state() == TRAJ_EXEC_DONE, "state=%d msg=%s", traj_exec_state(),
        traj_exec_last_message());

  double x, y, z, phi;
  final_pose(&x, &y, &z, &phi);
  CHECK(fabs(x - 250) < 0.1 && fabs(y + 150) < 0.1 && fabs(z - (z0 - 60)) < 0.1,
        "diem cuoi (%.3f %.3f %.3f)", x, y, z);

  move_info_t mv[32];
  int n = group_moves(mv, 32);
  /* Chang 1 (nang Z tu z0 len z0) khong truc nao di -> bo qua: con 5 doan */
  CHECK(n == 5, "so doan co lenh = %d (can 5)", n);

  double want[5] = {txy, tz, tz, txy, tz};

  for (int k = 0; k < n && k < 5; k++)
  {
    double dur = (double)(mv[k].t_max_finish - mv[k].t_first_cmd) / 1e6;
    double skew = (double)(mv[k].t_max_finish - mv[k].t_min_finish) / 1e6;
    CHECK(fabs(dur - want[k]) < 0.04, "doan %d: T that %.3f can %.3f", k + 1, dur, want[k]);
    CHECK(skew < 0.02, "doan %d: lech truc %.1f ms", k + 1, skew * 1000.0);
  }

  /* Khoang nghi giua cac doan nho (poll + doc vi tri) */
  for (int k = 1; k < n; k++)
  {
    double gap = (double)(mv[k].t_first_cmd - mv[k - 1].t_max_finish) / 1e6;
    CHECK(gap >= 0.0 && gap < 0.12, "nghi giua doan %d-%d = %.0f ms", k, k + 1, gap * 1000);
  }

  /* Tai diem 1 (sau doan 3) phai dung o dung x,y: kiem tra tai ranh gioi */
  printf("    tong thoi gian chay that: %.3f s (ke hoach 2 x (2x%.1f + %.1f) = %.1f s)\n",
         (double)(mv[n - 1].t_max_finish - mv[0].t_first_cmd) / 1e6, tz, txy,
         2 * (2 * tz + txy));
}

static void test_zero_motion(void)
{
  printf("[9] Dich trung vi tri hien tai: khong lenh nao\n");
  robot_joint_state_t zero = {0, 0, 0, 0};
  reset_world(&zero);

  double x, y, z;
  fk_pose(&zero, &x, &y, &z);
  robot_ik_target_t tgt = {x, y, z, 0};

  CHECK(traj_exec_ptp(&tgt, 3.0, false) == ESP_OK, "ptp");
  CHECK(traj_exec_state() == TRAJ_EXEC_DONE, "state=%d msg=%s", traj_exec_state(),
        traj_exec_last_message());
  CHECK(g_cmd_count == 0, "khong gui lenh (%d)", g_cmd_count);
}

static void test_from_arbitrary_pose(void)
{
  printf("[10] Chay tiep tu tu the bat ky (diem dau = encoder, khong phai Home)\n");
  robot_joint_state_t start = {-40, 55, -20, 12};
  reset_world(&start);

  robot_joint_state_t goal = {35, -30, -90, -20};
  double gx, gy, gz;
  fk_pose(&goal, &gx, &gy, &gz);
  robot_ik_target_t tgt = {gx, gy, gz, 35 - 30 - 20};

  CHECK(traj_exec_ptp(&tgt, 5.0, false) == ESP_OK, "ptp");
  CHECK(traj_exec_state() == TRAJ_EXEC_DONE, "state=%d msg=%s", traj_exec_state(),
        traj_exec_last_message());

  double x, y, z, phi;
  final_pose(&x, &y, &z, &phi);
  CHECK(fabs(x - gx) < 0.1 && fabs(y - gy) < 0.1 && fabs(z - gz) < 0.1 &&
            fabs(phi - (-15)) < 0.1,
        "FK(final)=(%.3f %.3f %.3f %.3f) dich (%.3f %.3f %.3f -15)", x, y, z, phi, gx, gy, gz);

  move_info_t mv[4];
  int n = group_moves(mv, 4);

  if (n == 1)
  {
    double dur = (double)(mv[0].t_max_finish - mv[0].t_first_cmd) / 1e6;
    double skew = (double)(mv[0].t_max_finish - mv[0].t_min_finish) / 1e6;
    CHECK(fabs(dur - 5.0) < 0.03 && skew < 0.02, "dur=%.3f skew=%.1fms", dur, skew * 1000);
  }
  else
  {
    CHECK(false, "so doan = %d", n);
  }
}

static void test_straight_arm_start(void)
{
  printf("[11] Xuat phat khi tay duoi thang (q2 = 0, r = l1 + l2): IK khong bi loi lam tron\n");
  int bad = 0;

  for (double q1 = -120; q1 <= 120; q1 += 7.3)
  {
    robot_joint_state_t start = {q1, 0, -10, 0};
    reset_world(&start);
    robot_ik_target_t tgt = {300, 100, 80, 0};
    esp_err_t err = traj_exec_ptp(&tgt, 4.0, true);

    if (err != ESP_OK)
    {
      bad++;
    }
  }

  CHECK(bad == 0, "%d goc q1 xuat phat loi (q2 = 0)", bad);
}

static void test_ptp2(void)
{
  printf("[12] PTP nhap diem dau + diem cuoi (khop run_plot p2p --P0 --Pf)\n");
  robot_joint_state_t zero = {0, 0, 0, 0};
  robot_ik_target_t pf = {300, 100, 80, 0};

  /* Robot o Home, P0 nhap dung */
  reset_world(&zero);
  robot_ik_target_t p0 = {385, 0, 151, 0};
  CHECK(traj_exec_ptp2(&p0, &pf, 4.0, false) == ESP_OK, "ptp2");
  CHECK(traj_exec_state() == TRAJ_EXEC_DONE, "state=%d msg=%s", traj_exec_state(),
        traj_exec_last_message());
  double x, y, z, phi;
  final_pose(&x, &y, &z, &phi);
  CHECK(fabs(x - 300) < 0.1 && fabs(y - 100) < 0.1 && fabs(z - 80) < 0.1, "dich (%.2f %.2f %.2f)", x, y, z);

  /* Lech trong dung sai 1 mm: van chay */
  reset_world(&zero);
  robot_ik_target_t p0_near = {384.2, 0.5, 150.5, 1.0};
  CHECK(traj_exec_ptp2(&p0_near, &pf, 4.0, true) == ESP_OK, "lech nho van nhan");

  /* Robot KHONG o P0 (nhap sai 10 mm): tu choi, khong chay */
  reset_world(&zero);
  robot_ik_target_t p0_bad = {375, 0, 151, 0};
  CHECK(traj_exec_ptp2(&p0_bad, &pf, 4.0, false) == ESP_ERR_INVALID_STATE, "sai diem dau");
  CHECK(g_cmd_count == 0 && !traj_exec_busy(), "khong chay");

  /* Sai phi 5 do */
  reset_world(&zero);
  robot_ik_target_t p0_phi = {385, 0, 151, 5};
  CHECK(traj_exec_ptp2(&p0_phi, &pf, 4.0, false) == ESP_ERR_INVALID_STATE, "sai phi");

  /* NULL / NaN */
  reset_world(&zero);
  CHECK(traj_exec_ptp2(NULL, &pf, 4.0, false) == ESP_ERR_INVALID_ARG, "p0 NULL");
  robot_ik_target_t p0_nan = {NAN, 0, 151, 0};
  CHECK(traj_exec_ptp2(&p0_nan, &pf, 4.0, false) == ESP_ERR_INVALID_ARG, "p0 NaN");
  CHECK(!traj_exec_busy(), "khong ket busy");
}

int main(void)
{
  test_profile();
  test_ptp_home();
  test_check_and_limits();
  test_not_ready();
  test_faults();
  test_driver_reject_and_fallback();
  test_arrival();
  test_seq();
  test_zero_motion();
  test_from_arbitrary_pose();
  test_straight_arm_start();
  test_ptp2();

  printf("\n%d kiem tra, %d loi\n", g_checks, g_fails);
  return g_fails == 0 ? 0 : 1;
}
