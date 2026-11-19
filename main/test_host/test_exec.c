/* ============================================================================
 * test_exec.c - KIEM TRA traj_exec.c (state machine, tuan tu 2 doan, dung, loi)
 * TREN MAY TINH voi driver GIA LAP.
 *
 * Chay: main/test_host/run.sh
 *
 * GIOI HAN CUA BAI TEST NAY (doc ky):
 *   - Driver gia lap la mo hinh DON GIAN do chinh tac gia viet: dong co duoi
 *     theo toc do lenh voi tre bac 1 (30 ms), dung khi toi dich, tu choi 0x34 /
 *     0x3A khi trang thai khong hop (giong 0x85 trong manual). Mo hinh KHONG
 *     phai driver that: khong biet Axis Acc Time, khong biet dao chieu giua
 *     chung, khong co dong co / tai / ma sat.
 *   - Dong ho la dong ho AO; moi giao dich RS485 gia lap ton bus_us.
 *   => Test chung minh LOGIC (trinh tu, dieu kien dung, bao loi), KHONG chung
 *      minh robot that bam quy dao.
 * ============================================================================
 */

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "ezservo_protocol.h"
#include "json_api.h"
#include "robot_ctrl.h"
#include "traj_exec.h"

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

/* ============================================================================
 * CAU HINH ROBOT (GIONG main.c)
 * ============================================================================
 */

const uint8_t s_servo_ids[SERVO_COUNT] = {1, 2, 3, 4};

const traj_robot_t *robot_traj_config(void) {
  static traj_robot_t cfg = {
      .ik = {.l0 = 274.0, .l1 = 210.0, .l2 = 175.0, .l3 = 47.0, .k = 76.0},
      .sign = {-1.0, -1.0, 1.0, 1.0},
      .gear = {114.0, 19.8, 2.5, 4.5},
      .q3_mm_per_rev = 20.0,
      .pulse_per_rev = 10000.0,
  };
  return &cfg;
}

static robot_joint_state_t g_stored_hand;
static int g_store_calls;

void robot_joint_store_hand(const robot_joint_state_t *hand) {
  g_stored_hand = *hand;
  g_store_calls++;
}

bool robot_is_homing(uint8_t id) {
  (void)id;
  return false;
}

static char g_event_state[16];
static char g_event_reason[16];
static int g_event_calls;

void json_api_event_traj_done(const char *state, const char *reason,
                              const char *detail) {
  (void)detail;
  strlcpy(g_event_state, state, sizeof(g_event_state));
  strlcpy(g_event_reason, reason, sizeof(g_event_reason));
  g_event_calls++;
}

/* ============================================================================
 * DONG HO AO + DRIVER GIA LAP
 * ============================================================================
 */

typedef struct {
  double pos, vel, vcmd, target;
  bool moving;
  int64_t t_cmd; // luc nhan 0x34 gan nhat [us]
} mot_t;

static mot_t m[4];
static int64_t g_now;     // [us]
static int g_bus_us;      // thoi gian moi giao dich
static bool g_servo_off;  // gia lap Servo OFF
static int g_timeout_axis; // truc bi mat phan hoi 0x53 sau g_timeout_after
static int64_t g_timeout_after;
static int64_t g_alarm_after; // alarm sau thoi diem nay (<0: khong)
static int g_stuck_axis;      // truc ket (khong quay)
static int g_refuse_axis;     // truc bi tu choi 0x3A (status 0x85) den g_refuse_until
static int64_t g_refuse_until;
static int64_t g_start_refuse_us; // gia lap: 0x3A bi tu choi trong khoang nay sau 0x34
static int g_acc_ms = 100;         // Axis Acc Time tra ve cho parameter 3
static int c_refused;              // so lan mock tu choi 0x3A
static int64_t g_hook_at;     // goi g_hook sau thoi diem nay (mot lan)
static void (*g_hook)(void);

static int c_move, c_override, c_stop, c_estop;
static int g_idle_starts;
static traj_pose_t g_idle_start_pose[4];
static int c_override_after_stop;
static bool g_stopped_seen;

int64_t esp_timer_get_time(void) { return g_now; }

static void step_ms(double dt_s) {
  for (int a = 0; a < 4; a++) {
    if (!m[a].moving) {
      continue;
    }

    if (a == g_stuck_axis) {
      continue;
    }

    double dir = (m[a].target >= m[a].pos) ? 1.0 : -1.0;
    double want = dir * m[a].vcmd;

    m[a].vel += (want - m[a].vel) * (1.0 - exp(-dt_s / 0.03));

    double np = m[a].pos + m[a].vel * dt_s;

    if ((np - m[a].target) * dir >= 0.0) {
      np = m[a].target;
      m[a].vel = 0.0;
      m[a].moving = false;
    }

    m[a].pos = np;
  }
}

static void sim_advance(int64_t us) {
  while (us > 0) {
    int64_t dt = us > 1000 ? 1000 : us;

    step_ms(dt * 1e-6);
    g_now += dt;
    us -= dt;

    if (g_hook != NULL && g_now >= g_hook_at) {
      void (*h)(void) = g_hook;

      g_hook = NULL;
      h();
    }
  }
}

static void bus(void) { sim_advance(g_bus_us); }

void vTaskDelay(TickType_t ticks) { sim_advance((int64_t)ticks * 10000); }
void taskYIELD(void) { sim_advance(1000); }
void vTaskDelete(TaskHandle_t h) { (void)h; }

BaseType_t xTaskCreate(TaskFunction_t fn, const char *name, uint32_t stack,
                       void *arg, int prio, TaskHandle_t *out) {
  (void)name;
  (void)stack;
  (void)prio;
  (void)out;
  fn(arg); // chay dong bo tren dong ho ao
  return pdPASS;
}

static bool all_idle(void) {
  for (int a = 0; a < 4; a++) {
    if (m[a].moving) {
      return false;
    }
  }

  return true;
}

static int idx(uint8_t id) { return id - 1; }

static traj_pose_t pose_now(void);

esp_err_t ezservo_get_axis_status(uint8_t id, uint32_t *status,
                                  uint32_t timeout_ms) {
  (void)timeout_ms;
  bus();

  uint32_t st = 0;

  if (!g_servo_off) {
    st |= EZSERVO_FLAG_SERVO_ON;
  }

  if (m[idx(id)].moving) {
    st |= EZSERVO_FLAG_MOTIONING;
  }

  if (g_alarm_after >= 0 && g_now > g_alarm_after) {
    st |= EZSERVO_FLAG_ERROR_ALL;
  }

  *status = st;
  return ESP_OK;
}

esp_err_t ezservo_get_parameter(uint8_t id, uint8_t no, int32_t *v,
                                uint32_t timeout_ms) {
  (void)id;
  (void)timeout_ms;
  bus();
  *v = (no == 1) ? 500000 : (no == 3 ? g_acc_ms : 100); // Max Speed, Acc, Dec
  return ESP_OK;
}

esp_err_t ezservo_get_actual_pos(uint8_t id, int32_t *pos, uint32_t timeout_ms) {
  (void)timeout_ms;
  bus();

  if (idx(id) == g_timeout_axis && g_now > g_timeout_after) {
    return ESP_ERR_TIMEOUT;
  }

  *pos = (int32_t)lround(m[idx(id)].pos);
  return ESP_OK;
}

esp_err_t ezservo_move_abs_pos(uint8_t id, int32_t abs_pos, uint32_t speed_pps,
                               uint32_t timeout_ms) {
  (void)timeout_ms;
  bus();

  mot_t *x = &m[idx(id)];

  if (x->moving) {
    return ESP_FAIL; // 0x85: dang chay
  }

  if (all_idle() && g_idle_starts < 4) {
    g_idle_start_pose[g_idle_starts++] = pose_now();
  }

  c_move++;
  x->t_cmd = g_now;
  x->target = abs_pos;
  x->vcmd = speed_pps;
  x->moving = (fabs(x->target - x->pos) >= 1.0);
  return ESP_OK;
}

esp_err_t ezservo_velocity_override(uint8_t id, uint32_t speed_pps,
                                    uint32_t timeout_ms) {
  (void)timeout_ms;
  bus();

  if (g_stopped_seen) {
    c_override_after_stop++;
  }

  mot_t *x = &m[idx(id)];

  if (!x->moving || speed_pps <= 30) {
    return ESP_FAIL;
  }

  if (idx(id) == g_refuse_axis && g_now < g_refuse_until) {
    c_refused++;
    return ESP_FAIL; // gia lap driver tu choi 0x3A du motor dang chay
  }

  if (g_start_refuse_us > 0 && (g_now - x->t_cmd) < g_start_refuse_us) {
    c_refused++;
    return ESP_FAIL; // gia lap: driver chua nhan override khi dang tang toc sau 0x34
  }

  c_override++;
  x->vcmd = speed_pps;
  return ESP_OK;
}

uint8_t ezservo_last_status(void) { return 0x85; }
void ezservo_set_quiet_reject(bool quiet) { (void)quiet; }

esp_err_t ezservo_move_stop(uint8_t id, uint32_t timeout_ms) {
  (void)timeout_ms;
  bus();
  c_stop++;
  g_stopped_seen = true;
  m[idx(id)].moving = false;
  m[idx(id)].vel = 0.0;
  return ESP_OK;
}

esp_err_t ezservo_emergency_stop(uint8_t id, uint32_t timeout_ms) {
  (void)timeout_ms;
  bus();
  c_estop++;
  g_stopped_seen = true;
  m[idx(id)].moving = false;
  m[idx(id)].vel = 0.0;
  return ESP_OK;
}

/* ---- Tien ich test ---- */

static void hand_at_pulses(robot_joint_state_t *hand) {
  const traj_robot_t *r = robot_traj_config();
  double drive[4];

  for (int a = 0; a < 4; a++) {
    drive[a] = traj_pulse_to_drive(r, a, m[a].pos);
  }

  traj_drive_to_hand(r, drive, hand);
}

static traj_pose_t pose_now(void) {
  robot_joint_state_t h;
  traj_pose_t p = {0};

  hand_at_pulses(&h);
  traj_pose_from_joint(robot_traj_config(), &h, &p);
  return p;
}

static double pose_dist(const traj_pose_t *a, const traj_pose_t *b) {
  return sqrt((a->x - b->x) * (a->x - b->x) + (a->y - b->y) * (a->y - b->y) +
              (a->z - b->z) * (a->z - b->z));
}

// Dat robot (da dung yen) tai pose p, reset moi bo dem / loi gia lap
static void sim_reset(const traj_pose_t *p) {
  const traj_robot_t *r = robot_traj_config();
  robot_joint_state_t q;
  int branch = 0;

  memset(m, 0, sizeof(m));
  g_now = 1000000;
  g_bus_us = 6000;
  g_servo_off = false;
  g_timeout_axis = -1;
  g_timeout_after = 0;
  g_alarm_after = -1;
  g_stuck_axis = -1;
  g_refuse_axis = -1;
  g_refuse_until = 0;
  g_start_refuse_us = 0;
  g_acc_ms = 100;
  c_refused = 0;
  g_hook = NULL;
  c_move = c_override = c_stop = c_estop = 0;
  g_idle_starts = 0;
  c_override_after_stop = 0;
  g_stopped_seen = false;
  g_event_calls = 0;
  g_event_state[0] = g_event_reason[0] = '\0';
  g_store_calls = 0;

  if (traj_ik_follow(&r->ik, p, NULL, &branch, &q) != ESP_OK) {
    printf("  (test) pose bat dau khong giai duoc IK\n");
    return;
  }

  double drive[4];

  traj_hand_to_drive(r, &q, drive);

  for (int a = 0; a < 4; a++) {
    m[a].pos = round(traj_drive_to_pulse(r, a, drive[a]));
    m[a].target = m[a].pos;
  }
}

static traj_request_t req_of(traj_pose_t p1, traj_pose_t p2, double t1,
                             double t2) {
  traj_request_t q = {
      .p1 = {p1.x, p1.y, p1.z, p1.phi},
      .p2 = {p2.x, p2.y, p2.z, p2.phi},
      .t1 = t1,
      .t2 = t2,
  };
  return q;
}

static void hook_cancel(void) { traj_exec_cancel(false); }
static void hook_estop(void) { traj_exec_cancel(true); }

static esp_err_t g_busy_probe_err;
static char g_busy_probe_reason[16];

static void hook_start_again(void) {
  traj_request_t q = req_of((traj_pose_t){250, 0, 150, 0},
                            (traj_pose_t){200, 100, 150, 0}, 2.0, 2.0);
  traj_plan_info_t info;

  g_busy_probe_err = traj_exec_start(&q, false, &info);
  strlcpy(g_busy_probe_reason, info.reason, sizeof(g_busy_probe_reason));
}

/* Cac diem dung chung */
static const traj_pose_t CUR = {150.0, 200.0, 150.0, 0.0};
static const traj_pose_t P1 = {250.0, 0.0, 150.0, 0.0};
static const traj_pose_t P2 = {200.0, -100.0, 120.0, 20.0};

static void expect_idle_and_stopped(const char *name) {
  CHECK(all_idle(), "%s: con truc dang chay sau khi ket thuc", name);
  CHECK(!traj_exec_busy(), "%s: busy van true sau khi ket thuc", name);
}

/* ---- 1. Chay day du: hien tai -> P1 -> P2 ---- */
static void test_full_sequence(void) {
  printf("[1] Chay day du hien tai -> P1 -> P2\n");

  sim_reset(&CUR);

  traj_request_t q = req_of(P1, P2, 2.5, 3.0);
  traj_plan_info_t info;
  esp_err_t err = traj_exec_start(&q, false, &info);

  CHECK(err == ESP_OK, "start: %s %s", info.reason, info.detail);
  CHECK(!info.approach_skipped, "khong duoc bo qua doan ve P1");
  CHECK(fabs(info.start_pose[0] - CUR.x) < 0.1 &&
            fabs(info.start_pose[1] - CUR.y) < 0.1,
        "vi tri bat dau phai lay tu 0x53: %.2f %.2f", info.start_pose[0],
        info.start_pose[1]);

  traj_status_t st;

  traj_exec_get_status(&st);
  CHECK(st.state == TRAJ_ST_DONE, "state=%s reason=%s %s",
        traj_exec_state_name(st.state), st.reason, st.detail);
  CHECK(st.reason[0] == '\0', "reason phai rong khi DONE");
  CHECK(strcmp(g_event_state, "done") == 0 && g_event_calls == 1,
        "su kien traj_done: %s x%d", g_event_state, g_event_calls);

  traj_pose_t end = pose_now();

  CHECK(pose_dist(&end, &P2) <= TRAJ_ARRIVE_TOL, "toi P2: lech %.3f mm",
        pose_dist(&end, &P2));
  CHECK(fabs(end.phi - P2.phi) <= TRAJ_ARRIVE_TOL, "phi lech %.3f",
        fabs(end.phi - P2.phi));

  // Hai lan bat dau doan (tat ca truc dung yen): lan 2 phai o P1
  CHECK(g_idle_starts == 2, "so lan bat dau doan = %d (mong doi 2)",
        g_idle_starts);

  if (g_idle_starts >= 2) {
    CHECK(pose_dist(&g_idle_start_pose[0], &CUR) < 0.5, "doan 1 bat dau tai CUR");
    CHECK(pose_dist(&g_idle_start_pose[1], &P1) <= TRAJ_ARRIVE_TOL,
          "doan 2 phai bat dau o P1 (dung yen): lech %.3f mm",
          pose_dist(&g_idle_start_pose[1], &P1));
  }

  CHECK(g_store_calls == 1, "s_joint phai dong bo tu encoder 1 lan");

  traj_pose_t hp = {0};

  traj_pose_from_joint(robot_traj_config(), &g_stored_hand, &hp);
  CHECK(pose_dist(&hp, &P2) <= TRAJ_ARRIVE_TOL, "s_joint dong bo tai P2");

  CHECK(st.cycles > 20 && st.overruns == 0, "cycles=%lu overruns=%lu",
        (unsigned long)st.cycles, (unsigned long)st.overruns);
  CHECK(st.max_track[0] < TRAJ_TRACK_ABORT && st.max_track[1] < TRAJ_TRACK_ABORT,
        "sai so bam %.2f %.2f %.2f %.2f", st.max_track[0], st.max_track[1],
        st.max_track[2], st.max_track[3]);
  CHECK(c_estop == 0 && c_stop == 0, "khong duoc gui lenh dung khi chay binh thuong");
  CHECK(c_override > 20, "phai co override moi chu ky (%d)", c_override);

  printf("    chu ky %lu ms, %lu vong, override %d, bam max %.2f/%.2f/%.2f/%.2f\n",
         (unsigned long)st.period_ms, (unsigned long)st.cycles, c_override,
         st.max_track[0], st.max_track[1], st.max_track[2], st.max_track[3]);
  expect_idle_and_stopped("1");
}

/* ---- 2. Da o P1: bo qua doan ve P1 ---- */
static void test_skip_approach(void) {
  printf("[2] Da o P1 -> bo qua doan hien tai -> P1\n");

  sim_reset(&P1);

  traj_request_t q = req_of(P1, P2, 2.5, 3.0);
  traj_plan_info_t info;
  esp_err_t err = traj_exec_start(&q, false, &info);

  CHECK(err == ESP_OK, "start: %s %s", info.reason, info.detail);
  CHECK(info.approach_skipped, "phai bo qua doan ve P1");
  CHECK(!info.seg_valid[0] && info.seg_valid[1], "chi doan 2 duoc kiem tra");

  traj_status_t st;

  traj_exec_get_status(&st);
  CHECK(st.state == TRAJ_ST_DONE, "state=%s %s %s",
        traj_exec_state_name(st.state), st.reason, st.detail);
  CHECK(st.approach_skipped, "status.approach_skipped");
  CHECK(g_idle_starts == 1, "chi 1 lan bat dau doan (%d)", g_idle_starts);

  traj_pose_t end = pose_now();

  CHECK(pose_dist(&end, &P2) <= TRAJ_ARRIVE_TOL, "toi P2 lech %.3f",
        pose_dist(&end, &P2));

  // Lech P1 trong dung sai (0.3 mm) van bo qua
  traj_pose_t near = P1;
  near.x += 0.3;
  sim_reset(&near);
  err = traj_exec_start(&q, true, &info);
  CHECK(err == ESP_OK && info.approach_skipped, "lech 0.3 mm van phai bo qua");

  // Lech 1.5 mm KHONG bo qua
  near.x = P1.x + 1.5;
  sim_reset(&near);
  err = traj_exec_start(&q, true, &info);
  CHECK(err == ESP_OK && !info.approach_skipped, "lech 1.5 mm phai chay doan ve P1");
  expect_idle_and_stopped("2");
}

/* ---- 3. Dung / E-stop giua duong ---- */
static void test_stop(void) {
  printf("[3] S va X giua duong\n");

  traj_request_t q = req_of(P1, P2, 2.5, 3.0);
  traj_plan_info_t info;
  traj_status_t st;

  // S trong doan 2 (sau ~3 s tinh tu luc bat dau)
  sim_reset(&CUR);
  g_hook_at = g_now + 4000000;
  g_hook = hook_cancel;
  traj_exec_start(&q, false, &info);
  traj_exec_get_status(&st);
  CHECK(st.state == TRAJ_ST_STOPPED, "S: state=%s", traj_exec_state_name(st.state));
  CHECK(strcmp(st.reason, "stop") == 0, "S: reason=%s", st.reason);
  CHECK(c_stop >= 4 && c_estop == 0, "S: stop=%d estop=%d", c_stop, c_estop);
  CHECK(c_override_after_stop == 0, "S: con gui override sau khi dung (%d)",
        c_override_after_stop);
  CHECK(strcmp(g_event_state, "stopped") == 0, "S: su kien %s", g_event_state);
  CHECK(g_store_calls == 1, "S: dong bo s_joint tu encoder");

  traj_pose_t at = pose_now();

  CHECK(pose_dist(&at, &P2) > 3.0, "S: khong duoc toi P2");
  expect_idle_and_stopped("3S");

  // X khan cap trong doan 1
  sim_reset(&CUR);
  g_hook_at = g_now + 1200000;
  g_hook = hook_estop;
  traj_exec_start(&q, false, &info);
  traj_exec_get_status(&st);
  CHECK(st.state == TRAJ_ST_STOPPED, "X: state=%s", traj_exec_state_name(st.state));
  CHECK(strcmp(st.reason, "emergency_stop") == 0, "X: reason=%s", st.reason);
  CHECK(c_estop >= 4, "X: estop=%d", c_estop);
  CHECK(g_idle_starts == 1, "X: khong duoc sang doan 2 (%d)", g_idle_starts);
  expect_idle_and_stopped("3X");
}

/* ---- 4. Loi trong luc chay ---- */
static void test_errors(void) {
  printf("[4] Loi bus / alarm / bam sai\n");

  traj_request_t q = req_of(P1, P2, 2.5, 3.0);
  traj_plan_info_t info;
  traj_status_t st;

  // Mat phan hoi 0x53 cua truc 2 giua duong
  sim_reset(&CUR);
  g_timeout_axis = 1;
  g_timeout_after = g_now + 1500000;
  traj_exec_start(&q, false, &info);
  traj_exec_get_status(&st);
  CHECK(st.state == TRAJ_ST_ERROR && strcmp(st.reason, "bus") == 0,
        "bus: state=%s reason=%s %s", traj_exec_state_name(st.state), st.reason,
        st.detail);
  CHECK(c_stop >= 4, "bus: phai dung ca 4 truc (stop=%d)", c_stop);
  CHECK(strcmp(g_event_state, "error") == 0, "bus: su kien %s", g_event_state);
  expect_idle_and_stopped("4bus");

  // Alarm
  sim_reset(&CUR);
  g_alarm_after = g_now + 1500000;
  traj_exec_start(&q, false, &info);
  traj_exec_get_status(&st);
  CHECK(st.state == TRAJ_ST_ERROR && strcmp(st.reason, "alarm") == 0,
        "alarm: state=%s reason=%s", traj_exec_state_name(st.state), st.reason);
  CHECK(c_estop >= 4, "alarm: dung khan cap (%d)", c_estop);
  expect_idle_and_stopped("4alarm");

  // Truc 0 bi ket -> sai so bam vuot nguong
  sim_reset(&CUR);
  g_stuck_axis = 0;
  traj_exec_start(&q, false, &info);
  traj_exec_get_status(&st);
  CHECK(st.state == TRAJ_ST_ERROR && strcmp(st.reason, "tracking") == 0,
        "tracking: state=%s reason=%s %s", traj_exec_state_name(st.state),
        st.reason, st.detail);
  CHECK(g_idle_starts == 1, "tracking: khong duoc sang doan 2");
  expect_idle_and_stopped("4track");
}

/* ---- 5. Tu choi truoc khi chay ---- */
static void test_rejects(void) {
  printf("[5] Tu choi truoc khi chay (khong gui lenh chuyen dong nao)\n");

  traj_request_t q = req_of(P1, P2, 2.5, 3.0);
  traj_plan_info_t info;
  esp_err_t err;

  // Servo OFF
  sim_reset(&CUR);
  g_servo_off = true;
  err = traj_exec_start(&q, false, &info);
  CHECK(err == ESP_ERR_INVALID_STATE && strcmp(info.reason, "servo_off") == 0,
        "servo off: %s %s", info.reason, info.detail);
  CHECK(c_move == 0 && !traj_exec_busy(), "servo off: khong duoc chay");

  // Motor dang chay
  sim_reset(&CUR);
  m[2].moving = true;
  m[2].target = m[2].pos + 5000;
  m[2].vcmd = 1000;
  err = traj_exec_start(&q, false, &info);
  CHECK(err == ESP_ERR_INVALID_STATE && strcmp(info.reason, "moving") == 0,
        "dang chay: %s", info.reason);

  // Du lieu sai
  sim_reset(&CUR);
  traj_request_t bad = q;
  bad.t2 = 0.0;
  err = traj_exec_start(&bad, false, &info);
  CHECK(err == ESP_ERR_INVALID_ARG, "T=0 phai INVALID_ARG");
  bad = q;
  bad.p2[1] = NAN;
  err = traj_exec_start(&bad, false, &info);
  CHECK(err == ESP_ERR_INVALID_ARG, "NaN phai INVALID_ARG");
  bad = q;
  bad.p1[0] = INFINITY;
  err = traj_exec_start(&bad, false, &info);
  CHECK(err == ESP_ERR_INVALID_ARG, "Inf phai INVALID_ARG");
  CHECK(c_move == 0, "du lieu sai: khong duoc chay");

  // 2 dau hop le nhung duong thang di qua vung cam (doan P1 -> P2)
  traj_pose_t a = {0.0, 300.0, 150.0, 0.0};
  traj_pose_t b = {0.0, -300.0, 150.0, 0.0};

  sim_reset(&a);
  traj_request_t path = req_of(a, b, 3.0, 8.0);
  err = traj_exec_start(&path, false, &info);
  CHECK(err == ESP_FAIL && strcmp(info.reason, "ik_path") == 0,
        "duong cam: err=%d %s %s", err, info.reason, info.detail);
  CHECK(info.approach_skipped, "duong cam: da o P1");
  CHECK(c_move == 0, "duong cam: khong duoc gui lenh chay");
  printf("    duong cam -> %s\n", info.detail);

  // Doan hien tai -> P1 khong hop le (P1 ngoai tam voi) -> khong chay gi ca
  traj_pose_t far = {600.0, 0.0, 150.0, 0.0};

  sim_reset(&CUR);
  traj_request_t far_q = req_of(far, P2, 3.0, 3.0);
  err = traj_exec_start(&far_q, false, &info);
  CHECK(err == ESP_FAIL && c_move == 0, "P1 ngoai tam voi: phai tu choi %s",
        info.reason);

  // Thoi gian qua ngan so voi toc do toi da
  sim_reset(&CUR);
  traj_request_t fast_q = req_of(P1, P2, 0.35, 0.35);
  err = traj_exec_start(&fast_q, false, &info);
  CHECK(err == ESP_FAIL && c_move == 0, "T qua ngan: err=%d %s", err, info.reason);
  printf("    T ngan -> [%s] %s\n", info.reason, info.detail);

  // Bus qua cham (moi giao dich 40 ms)
  sim_reset(&CUR);
  g_bus_us = 40000;
  err = traj_exec_start(&q, false, &info);
  CHECK(err == ESP_FAIL && strcmp(info.reason, "bus_slow") == 0, "bus cham: %s",
        info.reason);
  printf("    bus cham -> %s\n", info.detail);

  // Dry-run: khong chay, khong de lai trang thai busy
  sim_reset(&CUR);
  err = traj_exec_start(&q, true, &info);
  CHECK(err == ESP_OK && c_move == 0 && !traj_exec_busy(), "dry-run");
  CHECK(info.seg_valid[0] && info.seg_valid[1], "dry-run: 2 doan hop le");
  CHECK(g_event_calls == 0, "dry-run khong duoc phat su kien");

  // Dang chay quy dao -> start tiep bi chan
  sim_reset(&CUR);
  g_hook_at = g_now + 1500000;
  g_hook = hook_start_again;
  g_busy_probe_err = ESP_OK;
  g_busy_probe_reason[0] = '\0';
  err = traj_exec_start(&q, false, &info);
  CHECK(err == ESP_OK, "chay binh thuong khi co probe: %s", info.reason);
  CHECK(g_busy_probe_err == ESP_ERR_INVALID_STATE &&
            strcmp(g_busy_probe_reason, "busy") == 0,
        "start luc dang chay phai bi chan: %d %s", g_busy_probe_err,
        g_busy_probe_reason);
  expect_idle_and_stopped("5busy");
}

/* ---- 6. Driver tu choi 0x3A / motor tu dung giua duong ---- */
static void hook_stop_axis3(void) { m[3].moving = false; m[3].vel = 0.0; }

static void test_override_refusal(void) {
  printf("[6] 0x3A bi tu choi (0x85) va motor tu dung giua duong\n");

  // T dai de sai so bam nho khi truc mat dieu khien trong thoi gian ngan
  traj_request_t q = req_of(P1, P2, 12.0, 12.0);
  traj_plan_info_t info;
  traj_status_t st;

  // Tu choi tam thoi (motor van MOTIONING) sau thoi gian cho STARTING: tolerate,
  // khong dung quy dao, nhung PHAI duoc ghi nhan
  sim_reset(&CUR);
  g_refuse_axis = 0;
  g_refuse_until = g_now + 700000;
  traj_exec_start(&q, false, &info);
  traj_exec_get_status(&st);
  CHECK(st.state == TRAJ_ST_DONE, "tu choi tam thoi: state=%s %s %s",
        traj_exec_state_name(st.state), st.reason, st.detail);
  CHECK(st.refusals >= 1 && st.refusals <= 5, "refusals=%lu", (unsigned long)st.refusals);
  expect_idle_and_stopped("6a");

  // Tu choi MAI MAI du motor van chay: phai dung (driver hoac bam sai) va dung 4 truc
  sim_reset(&CUR);
  g_refuse_axis = 0;
  g_refuse_until = g_now + 1000000000;
  traj_exec_start(&q, false, &info);
  traj_exec_get_status(&st);
  CHECK(st.state == TRAJ_ST_ERROR &&
            (strcmp(st.reason, "driver") == 0 || strcmp(st.reason, "tracking") == 0),
        "tu choi mai: state=%s reason=%s", traj_exec_state_name(st.state), st.reason);
  CHECK(c_stop >= 4, "tu choi mai: phai dung ca 4 truc");
  printf("    tu choi mai -> [%s] %s\n", st.reason, st.detail);
  expect_idle_and_stopped("6b");

  // Motor 3 tu dung giua duong: nhan ra (0x40 khong MOTIONING), khoi dong lai bang 0x34
  sim_reset(&CUR);
  g_hook_at = g_now + 3000000;
  g_hook = hook_stop_axis3;
  traj_exec_start(&q, false, &info);
  traj_exec_get_status(&st);
  CHECK(st.state == TRAJ_ST_DONE, "motor tu dung: state=%s reason=%s %s",
        traj_exec_state_name(st.state), st.reason, st.detail);
  traj_pose_t end = pose_now();
  CHECK(pose_dist(&end, &P2) <= TRAJ_ARRIVE_TOL, "van phai toi P2: lech %.3f mm",
        pose_dist(&end, &P2));
  expect_idle_and_stopped("6c");
}

/* ---- 7. Thoi gian cho STARTING: khong gui 0x3A khi driver dang tang toc ---- */
static void test_start_hold(void) {
  printf("[7] Cho STARTING (Axis Acc Time) truoc khi gui 0x3A\n");

  traj_request_t q = req_of(P1, P2, 12.0, 12.0);
  traj_plan_info_t info;
  traj_status_t st;

  // Gia lap driver KHONG nhan 0x3A trong 300 ms sau 0x34; Acc Time = 400 ms
  // -> thoi gian cho (400 + 80 ms) > 300 ms: khong duoc co 1 lenh nao bi tu choi
  sim_reset(&CUR);
  g_acc_ms = 400;
  g_start_refuse_us = 300000;
  traj_exec_start(&q, false, &info);
  traj_exec_get_status(&st);
  CHECK(st.state == TRAJ_ST_DONE, "state=%s %s %s", traj_exec_state_name(st.state),
        st.reason, st.detail);
  CHECK(c_refused == 0 && st.refusals == 0, "khong tu choi: mock=%d status=%lu", c_refused,
        (unsigned long)st.refusals);
  CHECK(info.drv_acc_ms[0] == 400, "info co Acc Time: %lu", (unsigned long)info.drv_acc_ms[0]);
  expect_idle_and_stopped("7a");

  // Neu driver tu choi LAU hon Acc + Dec Time ma van MOTIONING -> loi driver co chan doan
  sim_reset(&CUR);
  g_acc_ms = 100;
  g_start_refuse_us = 5000000;
  traj_exec_start(&q, false, &info);
  traj_exec_get_status(&st);
  CHECK(st.state == TRAJ_ST_ERROR && strcmp(st.reason, "driver") == 0,
        "tu choi lau: state=%s reason=%s", traj_exec_state_name(st.state), st.reason);
  CHECK(st.refusals >= 5 && st.refusals < 20, "refusals=%lu", (unsigned long)st.refusals);
  expect_idle_and_stopped("7b");
}

/* ---- 8. Thoat HOME (ky di) bang noi suy khop roi chay Cartesian ---- */
static void test_home_exit(void) {
  printf("[8] Bat dau tai HOME (q2 = 0, ky di)\n");

  traj_request_t q = req_of(P1, P2, 8.0, 8.0);
  traj_plan_info_t info;
  traj_status_t st;

  sim_reset(&CUR);

  for (int a = 0; a < 4; a++) {
    m[a].pos = 0.0;
    m[a].target = 0.0;
  }

  // Kiem tra truoc (dry-run) bao ro: doan khop
  esp_err_t e = traj_exec_start(&q, true, &info);
  CHECK(e == ESP_OK, "dry-run tu Home: %s %s", info.reason, info.detail);
  CHECK(info.approach_joint, "phai la doan khop");
  CHECK(c_move == 0, "dry-run khong gui lenh chuyen dong");

  // Chay that
  e = traj_exec_start(&q, false, &info);
  traj_exec_get_status(&st);
  CHECK(e == ESP_OK && st.state == TRAJ_ST_DONE, "chay tu Home: state=%s %s %s",
        traj_exec_state_name(st.state), st.reason, st.detail);
  traj_pose_t end = pose_now();
  CHECK(pose_dist(&end, &P2) <= TRAJ_ARRIVE_TOL, "toi P2: lech %.3f mm", pose_dist(&end, &P2));
  expect_idle_and_stopped("8a");

  // P1 chinh la diem ky di (r = 385): tu choi, khong chay lenh nao
  sim_reset(&CUR);
  for (int a = 0; a < 4; a++) {
    m[a].pos = 0.0;
    m[a].target = 0.0;
  }
  traj_pose_t pk = {385.0, 0.0, 151.0, 0.0};
  traj_request_t qk = req_of(pk, P2, 8.0, 8.0);
  e = traj_exec_start(&qk, true, &info);
  CHECK(e != ESP_OK, "P1 o ky di phai bi tu choi");
  printf("    P1 ky di -> [%s] %s\n", info.reason, info.detail);
  CHECK(c_move == 0, "khong gui lenh");
}

/* ---- 9. Goi y T khi qua nhanh (khong tu doi T) ---- */
static void test_suggest_T(void) {
  printf("[9] Qua nhanh: goi y T, khong tu doi T cua nguoi dung\n");

  traj_request_t q = req_of(P1, P2, 2.0, 2.0);
  traj_plan_info_t info;

  // Axis Acc Time = 5 s -> gia toc toi da cua driver rat thap
  sim_reset(&CUR);
  g_acc_ms = 5000;
  esp_err_t e = traj_exec_start(&q, true, &info);
  CHECK(e != ESP_OK && (strcmp(info.reason, "accel") == 0 || strcmp(info.reason, "speed") == 0),
        "phai bi tu choi vi gia toc / toc do: %s", info.reason);
  printf("    -> [%s] %s\n", info.reason, info.detail);

  double Ts = info.suggest_T[0] > 0 ? info.suggest_T[0] : info.suggest_T[1];
  CHECK(Ts > 2.0, "goi y T > T cua ban: %.2f", Ts);
  CHECK(c_move == 0, "chi kiem tra: khong gui lenh chuyen dong");

  // Doan 1 bi loi truoc, T cua doan 2 chi biet sau khi sua doan 1: thu lan luot
  traj_request_t q2 = q;

  if (info.suggest_T[0] > 0) {
    q2.t1 = info.suggest_T[0];
  }

  e = traj_exec_start(&q2, true, &info);

  if (e != ESP_OK && info.suggest_T[1] > 0) {
    q2.t2 = info.suggest_T[1];
    e = traj_exec_start(&q2, true, &info);
  }

  CHECK(e == ESP_OK, "dung T goi y (%.1f / %.1f) thi dat: %s %s", q2.t1, q2.t2, info.reason,
        info.detail);
}

int main(void) {
  test_full_sequence();
  test_skip_approach();
  test_stop();
  test_errors();
  test_rejects();
  test_override_refusal();
  test_start_hold();
  test_home_exit();
  test_suggest_T();

  printf("\nKET QUA: %d dat, %d loi\n", s_pass, s_fail);
  return s_fail == 0 ? 0 : 1;
}
