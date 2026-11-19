/* ============================================================================
 * json_api.c - GIAO TIEP JSON GIUA QT (UI) VA ESP32
 *
 * MUC LUC
 *   [1] QUY UOC GIAO THUC + DANH SACH LENH
 *   [2] INCLUDE
 *   [3] TIEN ICH TRA LOI / LOI
 *   [4] DOC THAM SO TU JSON
 *   [5] CHAY LENH CHO TUNG ID
 *   [6] CAC LENH (handler)
 *   [7] BANG LENH + DISPATCHER
 *   [8] SU KIEN BAT DONG BO
 *
 * LUONG CHAY:
 *   main.c: read_line -> handle_command -> dong bat dau '{'
 *     -> json_api_handle_line -> tim trong s_json_cmds[] -> handler
 *     -> goi lai cmd_* / robot_* trong main.c (CUNG logic voi lenh text)
 *     -> in 1 dong JSON phan hoi.
 * Lenh text cu (O R A S X Z ...) van hoat dong song song, khong bi anh huong.
 *
 * ----------------------------------------------------------------------------
 * [1] QUY UOC GIAO THUC
 * ----------------------------------------------------------------------------
 *  - Moi yeu cau / phan hoi la 1 dong JSON, ket thuc '\n'.
 *  - Yeu cau: {"cmd":"<ten>", ...tham so, "seq":<so, tuy chon>}
 *    "seq" (neu co) duoc ESP32 tra lai nguyen ven de UI doi chieu.
 *  - Thanh cong: {"ok":true,"cmd":"<ten>", ...}
 *  - That bai  : {"ok":false,"cmd":"<ten>","error":"<ma>","detail":"..",
 *                 "msg":"..","param":".."}
 *  - ok:true nghia la DRIVER DA NHAN LENH. Voi lenh chay (move/home/jog)
 *    KHONG co nghia robot da toi dich - hoi "status" de biet.
 *  - "id" la so 1..4 hoac "all" (bo "id" voi stop / estop / status =
 *    tat ca). Khi "all", phan hoi co "results":[{"id":1,"ok":true},...];
 *    ok tong = true khi MOI ID ok (rieng status / io_input: khi it nhat 1 ID
 *    tra loi, ID khong tra loi nam trong results[] voi ok:false).
 *  - Dong KHONG bat dau bang '{' trong luong ra la log / lenh text cu: UI
 *    chi can bo qua (hoac hien trong MonitorView, nho do thay duoc nguyen
 *    nhan loi cua driver).
 *
 *  Ma loi "error":
 *    bad_json | unknown_command | missing_parameter | invalid_parameter |
 *    out_of_range | invalid_id | invalid_state | timeout | driver_error | crc_error |
 *    invalid_response | no_solution | no_memory | not_confirmed |
 *    not_started | traj_rejected | esp_error
 *    ("detail" = ten ma loi ESP-IDF, "msg" = giai thich ngan de hien len UI;
 *    nguyen nhan chi tiet cua driver nam o dong log ngay truoc phan hoi.)
 *
 * ----------------------------------------------------------------------------
 *  DANH SACH LENH
 * ----------------------------------------------------------------------------
 *  ping        {"cmd":"ping"}  -> {"fw":..,"api":1,"joints":4,
 *              "limits":{"q1":[min,max],..,"q4":[..]}}  (gioi han khop, = IK)
 *  servo       {"cmd":"servo","id":1,"on":true}       (xac nhan lai bang 0x40)
 *                                                      -> {"id":1,"servo_on":true}
 *  move_joint  {"cmd":"move_joint","joints":[{"id":1,"value":30,"rpm":60},..]}
 *              value: do (q1,q2,q4) hoac mm (q3), o truc ra, quy uoc NHAP
 *              (giong lenh F). Kiem tra gioi han khop (out_of_range).
 *              -> {"q":[q1,q2,q3,q4],"x":..,"y":..,"z":..}
 *  move_xyz    {"cmd":"move_xyz","x":..,"y":..,"z":..,"phi":..,"rpm":[a,b,c,d]}
 *              rpm co the la 1 so (dung cho ca 4 khop).  (giong lenh K)
 *              -> {"q":[..],"x":..,"y":..,"z":..}
 *  start       {"cmd":"start"[,"on":false]} -> {"armed":true|false}
 *              CONG AN TOAN: chua start thi move_joint, move_xyz, home, jog,
 *              set_zero, doi relay deu bi tu choi "not_started". on=false:
 *              dung moi servo (giam toc) roi khoa lai. Luc khoi dong = chua
 *              start. ping / status tra "armed" de UI dong bo.
 *  stop        {"cmd":"stop"[,"id":1]}                 dung co giam toc (S)
 *  estop       {"cmd":"estop"[,"id":1]}   dung khan cap (X) VA khoa lai
 *              (armed=false) cho toi khi start lai.
 *  home        {"cmd":"home","id":1|"all"[,"dir":"-","rpm":60]}
 *              tim Home (N). Xong se co su kien rieng (muc [8]).
 *  jog         {"cmd":"jog","id":1,"dir":"+","rpm":30}  (J, dung bang stop)
 *  set_zero    {"cmd":"set_zero","id":1|"all"}          vi tri hien tai = 0 (Z)
 *  alarm_reset {"cmd":"alarm_reset","id":1|"all"}       (E)
 *  relay       {"cmd":"relay"[,"n":1|"all","on":true]}  -> {"relays":[..4 bool]}
 *  io_input    {"cmd":"io_input","id":1|"all"}          -> {"input":..,
 *              "limit_plus":..,"limit_minus":..,"origin":..}
 *  status      {"cmd":"status"[,"id":1|"all"]}          -> servo_on, moving,
 *              emg_stop, homing, origin_sensor, origin_ok, limit_plus,
 *              limit_minus, alarm  (doc that tu driver: 0x40 + 0x2E)
 *  fk          {"cmd":"fk"}  -> {"q":[..],"x":..,"y":..,"z":..,
 *              "source":"commanded"}  q = goc LENH gan nhat, khong phai encoder
 *  go_home     {"cmd":"go_home"[,"rpm":60]}  (can START; giong lenh GH)
 *              Chay TUYET DOI ca 4 khop ve goc 0 (dung sau khi da Home / set_zero).
 *              KHONG tim Home. -> {"q":[..],"x":..,"y":..,"z":..}
 *  traj_start  {"cmd":"traj_start","p1":[x,y,z,phi],"p2":[x,y,z,phi],
 *              "t1":<s>,"t2":<s>[,"dry_run":true]}  (can START; giong lenh Q)
 *              Quy dao bac 5 Cartesian: hien tai -> P1 (t1) -> dung -> P2 (t2)
 *              -> dung. mm / do / giay. Bo qua doan ve P1 neu da o P1 (<= 0.5).
 *              Kiem tra truoc toan duong; tu choi -> error "traj_rejected"
 *              (+ "reason","why") hoac invalid_state / timeout ... ok:true =
 *              task da chay; xong bao bang su kien traj_done.
 *              -> {"started":true,"approach_skipped":false,"start":[..],
 *                  "period_ms":..,"bus_ms":..,"peak_pps":[[4 so],[4 so]]}
 *  traj_status {"cmd":"traj_status"} -> {"state":"idle|approach_p1|move_p1_p2|
 *              done|stopped|error","busy":..,"segment":..,"progress":0..1,
 *              "seg_time":..,"seg_T":..,"cycles":..,"overruns":..,
 *              "max_late_ms":..,"max_track":[4 so],"reason":"..","why":".."}
 *  Dung quy dao: lenh "stop" / "estop" (huy quy dao va dung ca 4 truc).
 *  Khi dang chay quy dao, move_joint / move_xyz / home / jog / set_zero /
 *  servo off bi chan (invalid_state).
 *
 *  Su kien (khong co yeu cau):
 *    {"event":"home_done","id":1,"result":"origin","ok":true}
 *    {"event":"traj_done","state":"done|stopped|error","ok":..,"reason":"..",
 *     "why":".."}
 * ============================================================================
 */

/* ============================================================================
 * [2] INCLUDE
 * ============================================================================
 */

#include <ctype.h>
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "cJSON.h"
#include "esp_err.h"
#include "esp_log.h"

#include "ezservo_protocol.h"
#include "json_api.h"
#include "robot_ctrl.h"
#include "traj_exec.h"
#include "robot_ik.h" // Q1_MIN.. Q4_MAX: gioi han khop dung chung voi IK

#define JSON_API_VERSION 1
#define JSON_FW_NAME "ezservo-robot"

typedef bool (*json_handler_t)(const cJSON *req, cJSON *resp);

typedef struct {
  const char *name;
  json_handler_t handler;
} json_cmd_entry_t;

static volatile bool s_json_seen = false;

/*
 * s_armed: cong an toan START. Mac dinh false luc khoi dong. Lenh chay (move_joint,
 * move_xyz, home, jog, set_zero, doi relay) bi tu choi "not_started" cho toi khi
 * UI gui "start". "estop" va "start" on=false dua ve false. Chi ap dung cho
 * lenh JSON, lenh text tren monitor khong bi chan.
 */
static volatile bool s_armed = false;

bool json_api_seen(void) { return s_json_seen; }

/* ============================================================================
 * [3] TIEN ICH TRA LOI / LOI
 * ============================================================================
 */

/*
 * esp_err_to_code: doi ma loi ESP-IDF (tu ezservo_*) sang ma loi JSON.
 *   ESP_FAIL = driver tra status khac OK (nguyen nhan that: dong log
 *   "driver bao loi, frame 0x.., status 0x.." cua ezservo_transact).
 */
static const char *esp_err_to_code(esp_err_t err) {
  switch (err) {
  case ESP_ERR_TIMEOUT:
    return "timeout";
  case ESP_ERR_INVALID_ARG:
    return "invalid_parameter";
  case ESP_ERR_INVALID_STATE:
    return "invalid_state";
  case ESP_ERR_INVALID_CRC:
    return "crc_error";
  case ESP_ERR_INVALID_RESPONSE:
  case ESP_ERR_INVALID_SIZE:
    return "invalid_response";
  case ESP_ERR_NOT_FOUND:
    return "not_found";
  case ESP_ERR_NO_MEM:
    return "no_memory";
  case ESP_FAIL:
    return "driver_error";
  default:
    return "esp_error";
  }
}

// error_message: cau giai thich ngan (khong dau) de UI in ra log
static const char *error_message(const char *code) {
  if (strcmp(code, "bad_json") == 0) {
    return "dong lenh khong phai JSON hop le (hoac qua dai)";
  }
  if (strcmp(code, "unknown_command") == 0) {
    return "lenh khong ton tai";
  }
  if (strcmp(code, "missing_parameter") == 0) {
    return "thieu tham so bat buoc";
  }
  if (strcmp(code, "invalid_id") == 0) {
    return "ID phai la 1~4 hoac \"all\"";
  }
  if (strcmp(code, "out_of_range") == 0) {
    return "gia tri khop vuot gioi han (xem limits trong ping)";
  }
  if (strcmp(code, "invalid_parameter") == 0) {
    return "tham so sai kieu / ngoai pham vi (xem dong log ngay truoc)";
  }
  if (strcmp(code, "invalid_state") == 0) {
    return "trang thai hien tai khong cho phep (Limit ON, dang tim Home, "
           "servo OFF...)";
  }
  if (strcmp(code, "timeout") == 0) {
    return "driver khong phan hoi: kiem tra day RS485, ID, nguon";
  }
  if (strcmp(code, "driver_error") == 0) {
    return "driver tu choi lenh: xem dong log 'driver bao loi ... status' "
           "(Servo OFF, Alarm, dang chay lenh khac...)";
  }
  if (strcmp(code, "crc_error") == 0) {
    return "phan hoi tu driver sai CRC: kiem tra nhieu / day RS485";
  }
  if (strcmp(code, "invalid_response") == 0) {
    return "phan hoi tu driver sai khung / sai ID";
  }
  if (strcmp(code, "no_solution") == 0) {
    return "khong co nghiem dong hoc nghich: diem ngoai tam voi hoac vuot "
           "gioi han khop";
  }
  if (strcmp(code, "no_memory") == 0) {
    return "het bo nho";
  }
  if (strcmp(code, "not_confirmed") == 0) {
    return "driver nhan lenh nhung trang thai doc lai khong dung y";
  }
  if (strcmp(code, "traj_rejected") == 0) {
    return "quy dao bi tu choi truoc khi chay, xem reason / why";
  }
  if (strcmp(code, "not_started") == 0) {
    return "chua START: bam START truoc khi move / home / set_zero / jog / "
           "relay";
  }
  return "loi khac, xem detail va dong log";
}

/*
 * fill_error: ghi error / detail / msg vao obj.
 *   code_override: ma loi rieng cua lenh (vd "no_solution"), NULL = suy ra tu
 *   err.
 */
static void fill_error(cJSON *obj, esp_err_t err, const char *code_override) {
  const char *code =
      (code_override != NULL) ? code_override : esp_err_to_code(err);

  cJSON_AddStringToObject(obj, "error", code);
  cJSON_AddStringToObject(obj, "detail", esp_err_to_name(err));
  cJSON_AddStringToObject(obj, "msg", error_message(code));
}

// fail_esp: that bai do ma loi ESP. Tra false de handler return truc tiep.
static bool fail_esp(cJSON *resp, esp_err_t err, const char *code_override) {
  fill_error(resp, err, code_override);
  return false;
}

// fail_param: thieu / sai tham so "param". code = missing_parameter ...
static bool fail_param(cJSON *resp, const char *code, const char *param) {
  cJSON_AddStringToObject(resp, "error", code);
  cJSON_AddStringToObject(resp, "param", param);
  cJSON_AddStringToObject(resp, "msg", error_message(code));
  return false;
}

// json_send: in 1 dong JSON. Mot lan printf nen khong bi xen vao giua boi log
static void json_send(const cJSON *obj) {
  char *text = cJSON_PrintUnformatted(obj);

  if (text == NULL) {
    printf("\n{\"ok\":false,\"error\":\"no_memory\"}\n");
  } else {
    // '\n' dau dong: dam bao JSON luon nam dau dong du truoc do co "> "
    printf("\n%s\n", text);
    cJSON_free(text);
  }

  fflush(stdout);
}

/* ============================================================================
 * [4] DOC THAM SO TU JSON
 *
 * Moi ham tra true neu doc duoc; false thi resp da duoc ghi san loi,
 * handler chi viec `return false`.
 * ============================================================================
 */

static const cJSON *get_item(const cJSON *req, const char *key) {
  return cJSON_GetObjectItemCaseSensitive((cJSON *)req, key);
}

// get_number: tham so bat buoc, kieu so
static bool get_number(const cJSON *req, cJSON *resp, const char *key,
                       double *out) {
  const cJSON *it = get_item(req, key);

  if (it == NULL) {
    return fail_param(resp, "missing_parameter", key);
  }

  if (!cJSON_IsNumber(it)) {
    return fail_param(resp, "invalid_parameter", key);
  }

  *out = it->valuedouble;
  return true;
}

// get_bool: tham so bat buoc, kieu true/false
static bool get_bool(const cJSON *req, cJSON *resp, const char *key,
                     bool *out) {
  const cJSON *it = get_item(req, key);

  if (it == NULL) {
    return fail_param(resp, "missing_parameter", key);
  }

  if (!cJSON_IsBool(it)) {
    return fail_param(resp, "invalid_parameter", key);
  }

  *out = cJSON_IsTrue(it);
  return true;
}

/*
 * get_dir: "dir" = "+" hoac "-".
 *   required = false va khong co "dir" -> *dir = NULL (dung mac dinh).
 */
static bool get_dir(const cJSON *req, cJSON *resp, bool required,
                    const char **dir) {
  const cJSON *it = get_item(req, "dir");

  *dir = NULL;

  if (it == NULL) {
    return required ? fail_param(resp, "missing_parameter", "dir") : true;
  }

  if (!cJSON_IsString(it) || it->valuestring == NULL ||
      (strcmp(it->valuestring, "+") != 0 &&
       strcmp(it->valuestring, "-") != 0)) {
    return fail_param(resp, "invalid_parameter", "dir");
  }

  *dir = it->valuestring;
  return true;
}

/*
 * get_ids: doc "id" -> danh sach ID.
 *   so 1..SERVO_COUNT -> 1 ID, *is_all = false
 *   "all"             -> ca SERVO_COUNT ID, *is_all = true
 *   khong co "id"     -> default_all ? tat ca : missing_parameter
 */
static bool get_ids(const cJSON *req, cJSON *resp, bool default_all,
                    uint8_t ids[SERVO_COUNT], int *count, bool *is_all) {
  const cJSON *it = get_item(req, "id");

  if (it == NULL) {
    if (!default_all) {
      return fail_param(resp, "missing_parameter", "id");
    }
  } else if (cJSON_IsNumber(it)) {
    double v = it->valuedouble;

    if (v < 1 || v > SERVO_COUNT || v != floor(v)) {
      return fail_param(resp, "invalid_id", "id");
    }

    ids[0] = (uint8_t)v;
    *count = 1;
    *is_all = false;
    return true;
  } else if (!(cJSON_IsString(it) && it->valuestring != NULL &&
               strcasecmp(it->valuestring, "all") == 0)) {
    return fail_param(resp, "invalid_id", "id");
  }

  for (int i = 0; i < SERVO_COUNT; i++) {
    ids[i] = s_servo_ids[i];
  }

  *count = SERVO_COUNT;
  *is_all = true;
  return true;
}

/* ============================================================================
 * [5] CHAY LENH CHO TUNG ID
 * ============================================================================
 */

/*
 * Ham lam viec cho 1 ID.
 *   item          : doi tuong de ghi them truong ket qua (vd servo_on)
 *   code_override : (out) ma loi rieng neu loi, NULL = suy ra tu esp_err_t
 */
typedef esp_err_t (*id_fn_t)(uint8_t id, void *ctx, cJSON *item,
                             const char **code_override);

/*
 * run_for_ids: goi fn cho tung ID, KHONG dung som khi 1 ID loi (stop / estop
 * can toi het cac ID).
 *   1 ID : ket qua ghi thang vao resp ("id":..).
 *   all  : "results":[{id, ok, ...}] ; loi dau tien ghi len resp.
 * Tra true neu moi ID deu OK.
 * any_ok_is_ok = true (lenh doc status / io_input): chi can 1 ID tra loi la
 * ok:true, ID khong tra loi (vd mat ket noi) nam trong results[] voi ok:false,
 * de UI van thay trang thai cac servo con lai.
 */
static bool run_for_ids(cJSON *resp, const uint8_t *ids, int count,
                        bool is_all, bool any_ok_is_ok, id_fn_t fn,
                        void *ctx) {
  cJSON *results = is_all ? cJSON_AddArrayToObject(resp, "results") : NULL;
  bool all_ok = true;
  bool any_ok = false;
  bool resp_has_error = false;

  for (int i = 0; i < count; i++) {
    cJSON *item = is_all ? cJSON_CreateObject() : resp;

    if (item == NULL) {
      return fail_esp(resp, ESP_ERR_NO_MEM, NULL);
    }

    cJSON_AddNumberToObject(item, "id", ids[i]);

    const char *override_code = NULL;
    esp_err_t err = fn(ids[i], ctx, item, &override_code);

    if (err == ESP_OK) {
      any_ok = true;
    } else {
      all_ok = false;

      fill_error(item, err, override_code);

      // "all": dua loi dau tien len muc tren cung de UI doc nhanh
      if (is_all && !resp_has_error) {
        fill_error(resp, err, override_code);
        resp_has_error = true;
      }
    }

    if (is_all) {
      cJSON_AddBoolToObject(item, "ok", err == ESP_OK);
      cJSON_AddItemToArray(results, item);
    }
  }

  // Doc status: co it nhat 1 ID tra loi thi bo loi cap tren cung
  if (any_ok_is_ok && any_ok) {
    if (resp_has_error) {
      cJSON_DeleteItemFromObjectCaseSensitive(resp, "error");
      cJSON_DeleteItemFromObjectCaseSensitive(resp, "detail");
      cJSON_DeleteItemFromObjectCaseSensitive(resp, "msg");
    }

    return true;
  }

  return all_ok;
}

/* ============================================================================
 * [6] CAC LENH (handler)
 * ============================================================================
 */

/*
 * require_armed: handler lenh chay goi dau tien. Chua START -> ghi loi
 * not_started vao resp va tra false.
 */
static bool require_armed(cJSON *resp) {
  if (s_armed) {
    return true;
  }

  cJSON_AddStringToObject(resp, "error", "not_started");
  cJSON_AddStringToObject(resp, "msg", error_message("not_started"));
  cJSON_AddBoolToObject(resp, "armed", false);
  return false;
}

/* ---- 6.1 ping ---- */

// add_limit: "name":[min,max]
static void add_limit(cJSON *obj, const char *name, double min, double max) {
  double v[2] = {min, max};
  cJSON *arr = cJSON_CreateDoubleArray(v, 2);

  if (arr != NULL) {
    cJSON_AddItemToObject(obj, name, arr);
  }
}

/*
 * h_ping: bat tay khi UI ket noi. Tra kem gioi han khop (cung gia tri voi IK)
 * de UI dat khoang nhap / slider theo ESP32 thay vi tu giu 1 ban sao.
 */
static bool h_ping(const cJSON *req, cJSON *resp) {
  cJSON_AddStringToObject(resp, "fw", JSON_FW_NAME);
  cJSON_AddNumberToObject(resp, "api", JSON_API_VERSION);
  cJSON_AddNumberToObject(resp, "joints", SERVO_COUNT);
  cJSON_AddBoolToObject(resp, "armed", s_armed);

  cJSON *limits = cJSON_AddObjectToObject(resp, "limits");

  if (limits != NULL) {
    add_limit(limits, "q1", Q1_MIN, Q1_MAX);
    add_limit(limits, "q2", Q2_MIN, Q2_MAX);
    add_limit(limits, "q3", Q3_MIN, Q3_MAX);
    add_limit(limits, "q4", Q4_MIN, Q4_MAX);
  }

  return true;
}

/* ---- 6.2 servo: bat / tat va XAC NHAN bang trang thai that (0x40) ---- */

/*
 * servo_confirm: doc 0x40 kiem tra co SERVO_ON dung voi lenh vua gui.
 * Manual Communication muc 3.5: ACK khong dong nghia co SERVO_ON da doi.
 * Cho toi 1500 ms, chi doc lai trang thai, KHONG gui lai lenh enable.
 * valid=false neu lan doc cuoi loi: khong tra trang thai cu nhu hien tai.
 */
static esp_err_t servo_confirm(uint8_t id, bool want_on, bool *actual,
                               bool *valid) {
  const TickType_t wait_ticks = pdMS_TO_TICKS(1500);
  const TickType_t poll_ticks = pdMS_TO_TICKS(50) > 0
                                    ? pdMS_TO_TICKS(50) : 1;
  const TickType_t start = xTaskGetTickCount();
  esp_err_t err = ESP_ERR_TIMEOUT;
  *valid = false;

  while (true) {
    TickType_t elapsed = xTaskGetTickCount() - start;
    if (elapsed >= wait_ticks)
      break;
    TickType_t remaining = wait_ticks - elapsed;
    uint32_t read_ms = pdTICKS_TO_MS(remaining);
    if (read_ms > SERVO_TIMEOUT_MS)
      read_ms = SERVO_TIMEOUT_MS;
    if (read_ms == 0)
      break;

    uint32_t status = 0;
    err = ezservo_get_axis_status(id, &status, read_ms);
    *valid = err == ESP_OK;
    if (*valid) {
      *actual = (status & EZSERVO_FLAG_SERVO_ON) != 0;

      if (*actual == want_on)
        return ESP_OK;
    }

    elapsed = xTaskGetTickCount() - start;
    if (elapsed >= wait_ticks)
      break;
    remaining = wait_ticks - elapsed;
    vTaskDelay(remaining < poll_ticks ? remaining : poll_ticks);
  }

  return *valid ? ESP_ERR_INVALID_STATE : err;
}

static esp_err_t fn_servo(uint8_t id, void *ctx, cJSON *item,
                          const char **code_override) {
  bool want_on = *(bool *)ctx;
  char *argv[1] = {want_on ? "ON" : "OFF"};

  esp_err_t err = cmd_servo(id, 1, argv);

  if (err != ESP_OK) {
    return err;
  }

  bool actual = false;
  bool valid = false;
  err = servo_confirm(id, want_on, &actual, &valid);
  if (valid)
    cJSON_AddBoolToObject(item, "servo_on", actual);

  if (err != ESP_OK) {
    *code_override = "not_confirmed";
    return err;
  }

  return ESP_OK;
}

static bool h_servo(const cJSON *req, cJSON *resp) {
  uint8_t ids[SERVO_COUNT];
  int count;
  bool is_all;
  bool on;

  if (!get_ids(req, resp, false, ids, &count, &is_all) ||
      !get_bool(req, resp, "on", &on)) {
    return false;
  }

  return run_for_ids(resp, ids, count, is_all, false, fn_servo, &on);
}

/* ---- 6.3 move_joint (lenh F) ---- */

// add_pose: ghi q[4] va x y z (tu FK) vao resp. Dung chung cho move/fk.
static bool add_pose(cJSON *resp) {
  robot_joint_state_t joint;
  robot_fk_result_t fk;

  esp_err_t err = robot_fk_get(&joint, &fk);

  if (err != ESP_OK) {
    return fail_esp(resp, err, NULL);
  }

  double q[SERVO_COUNT] = {joint.q1, joint.q2, joint.q3, joint.q4};
  cJSON *arr = cJSON_CreateDoubleArray(q, SERVO_COUNT);

  if (arr == NULL) {
    return fail_esp(resp, ESP_ERR_NO_MEM, NULL);
  }

  cJSON_AddItemToObject(resp, "q", arr);
  cJSON_AddNumberToObject(resp, "x", fk.position.x);
  cJSON_AddNumberToObject(resp, "y", fk.position.y);
  cJSON_AddNumberToObject(resp, "z", fk.position.z);
  return true;
}

// joint_in_range: gia tri khop id (1~4) nam trong gioi han Q?_MIN..Q?_MAX
static bool joint_in_range(int id, double v) {
  switch (id) {
  case 1:
    return v >= Q1_MIN && v <= Q1_MAX;
  case 2:
    return v >= Q2_MIN && v <= Q2_MAX;
  case 3:
    return v >= Q3_MIN && v <= Q3_MAX;
  case 4:
    return v >= Q4_MIN && v <= Q4_MAX;
  default:
    return false;
  }
}

/*
 * h_move_joint: doi "joints" thanh chuoi tham so giong lenh F roi goi
 * cmd_fk_move(). Moi khop: id, value, rpm.
 */
static bool h_move_joint(const cJSON *req, cJSON *resp) {
  if (!require_armed(resp)) {
    return false;
  }

  const cJSON *joints = get_item(req, "joints");

  if (joints == NULL) {
    return fail_param(resp, "missing_parameter", "joints");
  }

  int n = cJSON_IsArray(joints) ? cJSON_GetArraySize(joints) : 0;

  if (n < 1 || n > SERVO_COUNT) {
    return fail_param(resp, "invalid_parameter", "joints");
  }

  char text[SERVO_COUNT * 3][24];
  char *argv[SERVO_COUNT * 3];

  for (int i = 0; i < n; i++) {
    const cJSON *j = cJSON_GetArrayItem(joints, i);
    double id, value, rpm;

    if (!get_number(j, resp, "id", &id) ||
        !get_number(j, resp, "value", &value) ||
        !get_number(j, resp, "rpm", &rpm)) {
      return false; // resp da co loi (param = id / value / rpm)
    }

    // Gioi han khop (cung gia tri voi IK). Lenh text F khong kiem tra.
    if (id < 1 || id > SERVO_COUNT || id != floor(id)) {
      return fail_param(resp, "invalid_id", "id");
    }

    if (!joint_in_range((int)id, value)) {
      return fail_param(resp, "out_of_range", "value");
    }

    snprintf(text[i * 3], sizeof(text[0]), "%d", (int)id);
    snprintf(text[i * 3 + 1], sizeof(text[0]), "%.4f", value);
    snprintf(text[i * 3 + 2], sizeof(text[0]), "%.4f", rpm);

    for (int k = 0; k < 3; k++) {
      argv[i * 3 + k] = text[i * 3 + k];
    }
  }

  esp_err_t err = cmd_fk_move(n * 3, argv);

  if (err != ESP_OK) {
    return fail_esp(resp, err, NULL);
  }

  return add_pose(resp);
}

/* ---- 6.4 move_xyz (lenh K) ---- */

/*
 * h_move_xyz: x y z phi + rpm (1 so hoac mang 4 so) -> chuoi tham so giong
 * lenh K roi goi cmd_ik_move(). IK, chon nghiem, quy uoc dau deu o ESP32.
 */
static bool h_move_xyz(const cJSON *req, cJSON *resp) {
  if (!require_armed(resp)) {
    return false;
  }

  double v[4]; // x y z phi
  const char *const keys[4] = {"x", "y", "z", "phi"};

  for (int i = 0; i < 4; i++) {
    if (!get_number(req, resp, keys[i], &v[i])) {
      return false;
    }
  }

  // --- rpm: 1 so (cho ca 4 khop) hoac mang 4 so ---
  double rpm[SERVO_COUNT];
  const cJSON *r = get_item(req, "rpm");

  if (r == NULL) {
    return fail_param(resp, "missing_parameter", "rpm");
  }

  if (cJSON_IsNumber(r)) {
    for (int i = 0; i < SERVO_COUNT; i++) {
      rpm[i] = r->valuedouble;
    }
  } else if (cJSON_IsArray(r) && cJSON_GetArraySize(r) == SERVO_COUNT) {
    for (int i = 0; i < SERVO_COUNT; i++) {
      const cJSON *e = cJSON_GetArrayItem(r, i);

      if (!cJSON_IsNumber(e)) {
        return fail_param(resp, "invalid_parameter", "rpm");
      }

      rpm[i] = e->valuedouble;
    }
  } else {
    return fail_param(resp, "invalid_parameter", "rpm");
  }

  char text[8][24];
  char *argv[8];

  for (int i = 0; i < 4; i++) {
    snprintf(text[i], sizeof(text[0]), "%.4f", v[i]);
  }

  for (int i = 0; i < SERVO_COUNT; i++) {
    snprintf(text[4 + i], sizeof(text[0]), "%.4f", rpm[i]);
  }

  for (int i = 0; i < 8; i++) {
    argv[i] = text[i];
  }

  esp_err_t err = cmd_ik_move(8, argv);

  if (err != ESP_OK) {
    return fail_esp(resp, err,
                    (err == ESP_ERR_NOT_FOUND) ? "no_solution" : NULL);
  }

  return add_pose(resp);
}


/*
 * h_go_home: {"cmd":"go_home"[,"rpm":60]} - chay TUYET DOI ca 4 khop ve goc 0.
 * Khong tim Home (lenh "home" moi tim Home). Dung sau khi da Home / set_zero.
 */
static bool h_go_home(const cJSON *req, cJSON *resp) {
  if (!require_armed(resp)) {
    return false;
  }

  double rpm = 0.0;
  const cJSON *it = get_item(req, "rpm");

  if (it != NULL) {
    if (!cJSON_IsNumber(it) || it->valuedouble <= 0.0) {
      return fail_param(resp, "invalid_parameter", "rpm");
    }

    rpm = it->valuedouble;
  }

  esp_err_t err = robot_go_zero(rpm);

  if (err != ESP_OK) {
    return fail_esp(resp, err, NULL);
  }

  return add_pose(resp);
}

/* ---- 6.x traj_start / traj_status (quy dao bac 5 Cartesian, lenh Q) ---- */

// get_pose4: mang 4 so [x,y,z,phi] bat buoc
static bool get_pose4(const cJSON *req, cJSON *resp, const char *key,
                      double out[4]) {
  const cJSON *arr = get_item(req, key);

  if (arr == NULL) {
    return fail_param(resp, "missing_parameter", key);
  }

  if (!cJSON_IsArray(arr) || cJSON_GetArraySize(arr) != 4) {
    return fail_param(resp, "invalid_parameter", key);
  }

  for (int i = 0; i < 4; i++) {
    const cJSON *e = cJSON_GetArrayItem(arr, i);

    if (!cJSON_IsNumber(e)) {
      return fail_param(resp, "invalid_parameter", key);
    }

    out[i] = e->valuedouble;
  }

  return true;
}

/*
 * h_traj_start: {"cmd":"traj_start","p1":[x,y,z,phi],"p2":[x,y,z,phi],
 *                "t1":<s>,"t2":<s>,"dry_run":false}
 * ok:true = da kiem tra dat va task quy dao DA CHAY (dry_run: chi kiem tra).
 * Ket thuc bao bang su kien traj_done; hoi tien do bang traj_status.
 */
static bool h_traj_start(const cJSON *req, cJSON *resp) {
  if (!require_armed(resp)) {
    return false;
  }

  traj_request_t tr;

  if (!get_pose4(req, resp, "p1", tr.p1) || !get_pose4(req, resp, "p2", tr.p2) ||
      !get_number(req, resp, "t1", &tr.t1) ||
      !get_number(req, resp, "t2", &tr.t2)) {
    return false;
  }

  bool dry = false;
  const cJSON *it = get_item(req, "dry_run");

  if (it != NULL) {
    if (!cJSON_IsBool(it)) {
      return fail_param(resp, "invalid_parameter", "dry_run");
    }

    dry = cJSON_IsTrue(it);
  }

  traj_plan_info_t info;
  esp_err_t err = traj_exec_start(&tr, dry, &info);

  if (err != ESP_OK) {
    fill_error(resp, err, (err == ESP_FAIL) ? "traj_rejected" : NULL);
    cJSON_AddStringToObject(resp, "reason", info.reason);
    cJSON_AddStringToObject(resp, "why", info.detail);
    return false;
  }

  cJSON_AddBoolToObject(resp, "started", !dry);
  cJSON_AddBoolToObject(resp, "approach_skipped", info.approach_skipped);
  cJSON_AddItemToObject(resp, "start", cJSON_CreateDoubleArray(info.start_pose, 4));
  cJSON_AddNumberToObject(resp, "period_ms", info.period_ms);
  cJSON_AddNumberToObject(resp, "bus_ms", info.bus_round_ms);

  cJSON *peaks = cJSON_AddArrayToObject(resp, "peak_pps");

  if (peaks != NULL) {
    for (int sgm = 0; sgm < 2; sgm++) {
      cJSON_AddItemToArray(peaks,
                           cJSON_CreateDoubleArray(info.peak_pps[sgm], 4));
    }
  }

  return true;
}

// h_traj_status: trang thai / tien do / loi cua quy dao
static bool h_traj_status(const cJSON *req, cJSON *resp) {
  traj_status_t st;

  traj_exec_get_status(&st);

  cJSON_AddStringToObject(resp, "state", traj_exec_state_name(st.state));
  cJSON_AddBoolToObject(resp, "busy", traj_exec_busy());
  cJSON_AddNumberToObject(resp, "segment", st.segment);
  cJSON_AddBoolToObject(resp, "approach_skipped", st.approach_skipped);
  cJSON_AddNumberToObject(resp, "seg_time", st.seg_time);
  cJSON_AddNumberToObject(resp, "seg_T", st.seg_T);
  cJSON_AddNumberToObject(resp, "progress", st.progress);
  cJSON_AddNumberToObject(resp, "period_ms", st.period_ms);
  cJSON_AddNumberToObject(resp, "cycles", st.cycles);
  cJSON_AddNumberToObject(resp, "overruns", st.overruns);
  cJSON_AddNumberToObject(resp, "max_late_ms", st.max_late_ms);
  cJSON_AddItemToObject(resp, "max_track", cJSON_CreateDoubleArray(st.max_track, 4));
  cJSON_AddStringToObject(resp, "reason", st.reason);
  cJSON_AddStringToObject(resp, "why", st.detail);
  return true;
}

/* ---- 6.5 stop / estop / set_zero / alarm_reset ---- */

typedef esp_err_t (*cmd_fn_t)(uint8_t id, int argc, char **argv);

// fn_plain: lenh khong co tham so (ctx = con tro ham cmd_*)
static esp_err_t fn_plain(uint8_t id, void *ctx, cJSON *item,
                          const char **code_override) {
  cmd_fn_t fn = (cmd_fn_t)ctx;
  return fn(id, 0, NULL);
}

static bool h_stop(const cJSON *req, cJSON *resp) {
  uint8_t ids[SERVO_COUNT];
  int count;
  bool is_all;

  if (!get_ids(req, resp, true, ids, &count, &is_all)) {
    return false;
  }

  return run_for_ids(resp, ids, count, is_all, false, fn_plain, (void *)cmd_stop);
}

/*
 * h_estop: dung khan cap VA khoa lai (armed = false) cho toi khi "start" lai.
 * Khoa truoc khi gui de du RS485 loi van khong chay tiep duoc.
 */
static bool h_estop(const cJSON *req, cJSON *resp) {
  uint8_t ids[SERVO_COUNT];
  int count;
  bool is_all;

  s_armed = false;
  cJSON_AddBoolToObject(resp, "armed", false);

  if (!get_ids(req, resp, true, ids, &count, &is_all)) {
    return false;
  }

  return run_for_ids(resp, ids, count, is_all, false, fn_plain,
                     (void *)cmd_estop);
}

/*
 * h_start: {"cmd":"start"} mo khoa cac lenh chay. {"cmd":"start","on":false}
 * dung moi servo (co giam toc) roi khoa lai. Khong dung khan cap.
 */
static bool h_start(const cJSON *req, cJSON *resp) {
  bool on = true;
  const cJSON *it = get_item(req, "on");

  if (it != NULL) {
    if (!cJSON_IsBool(it)) {
      return fail_param(resp, "invalid_parameter", "on");
    }

    on = cJSON_IsTrue(it);
  }

  if (on) {
    s_armed = true;
    cJSON_AddBoolToObject(resp, "armed", true);
    return true;
  }

  s_armed = false;
  cJSON_AddBoolToObject(resp, "armed", false);

  uint8_t ids[SERVO_COUNT];

  for (int i = 0; i < SERVO_COUNT; i++) {
    ids[i] = s_servo_ids[i];
  }

  return run_for_ids(resp, ids, SERVO_COUNT, true, false, fn_plain,
                     (void *)cmd_stop);
}

static bool h_alarm_reset(const cJSON *req, cJSON *resp) {
  uint8_t ids[SERVO_COUNT];
  int count;
  bool is_all;

  if (!get_ids(req, resp, false, ids, &count, &is_all)) {
    return false;
  }

  return run_for_ids(resp, ids, count, is_all, false, fn_plain,
                     (void *)cmd_alarm_reset);
}

// set_zero: Z (0x56) roi dat goc khop da luu cua ID do = 0
static esp_err_t fn_set_zero(uint8_t id, void *ctx, cJSON *item,
                             const char **code_override) {
  esp_err_t err = cmd_zero(id, 0, NULL);

  if (err == ESP_OK) {
    robot_joint_zero(id);
  }

  return err;
}

static bool h_set_zero(const cJSON *req, cJSON *resp) {
  uint8_t ids[SERVO_COUNT];
  int count;
  bool is_all;

  if (!require_armed(resp) || !get_ids(req, resp, false, ids, &count, &is_all)) {
    return false;
  }

  return run_for_ids(resp, ids, count, is_all, false, fn_set_zero, NULL);
}

/* ---- 6.6 home (lenh N) ---- */

typedef struct {
  const char *dir; // NULL = mac dinh
  float rpm;       // <= 0 = mac dinh
} home_ctx_t;

static esp_err_t fn_home(uint8_t id, void *ctx, cJSON *item,
                         const char **code_override) {
  const home_ctx_t *h = (const home_ctx_t *)ctx;

  esp_err_t err = robot_home(id, h->dir, h->rpm);

  if (err == ESP_OK) {
    cJSON_AddBoolToObject(item, "started", true);
  }

  return err;
}

static bool h_home(const cJSON *req, cJSON *resp) {
  uint8_t ids[SERVO_COUNT];
  int count;
  bool is_all;
  home_ctx_t ctx = {.dir = NULL, .rpm = 0.0f};

  if (!require_armed(resp) || !get_ids(req, resp, false, ids, &count, &is_all) ||
      !get_dir(req, resp, false, &ctx.dir)) {
    return false;
  }

  // rpm tuy chon: co thi phai la so duong
  const cJSON *r = get_item(req, "rpm");

  if (r != NULL) {
    if (!cJSON_IsNumber(r) || r->valuedouble <= 0) {
      return fail_param(resp, "invalid_parameter", "rpm");
    }

    ctx.rpm = (float)r->valuedouble;
  }

  return run_for_ids(resp, ids, count, is_all, false, fn_home, &ctx);
}

/* ---- 6.7 jog (lenh J) ---- */

typedef struct {
  char dir[2];
  char rpm[24];
} jog_ctx_t;

static esp_err_t fn_jog(uint8_t id, void *ctx, cJSON *item,
                        const char **code_override) {
  jog_ctx_t *j = (jog_ctx_t *)ctx;
  char *argv[2] = {j->dir, j->rpm};

  return cmd_jog(id, 2, argv);
}

static bool h_jog(const cJSON *req, cJSON *resp) {
  uint8_t ids[SERVO_COUNT];
  int count;
  bool is_all;
  const char *dir;
  double rpm;

  if (!require_armed(resp) || !get_ids(req, resp, false, ids, &count, &is_all) ||
      !get_dir(req, resp, true, &dir) || !get_number(req, resp, "rpm", &rpm)) {
    return false;
  }

  jog_ctx_t ctx;
  ctx.dir[0] = dir[0];
  ctx.dir[1] = '\0';
  snprintf(ctx.rpm, sizeof(ctx.rpm), "%.4f", rpm);

  return run_for_ids(resp, ids, count, is_all, false, fn_jog, &ctx);
}

/* ---- 6.8 relay (P) ---- */

static void add_relay_states(cJSON *resp) {
  cJSON *arr = cJSON_AddArrayToObject(resp, "relays");

  for (int i = 0; i < RELAY_COUNT && arr != NULL; i++) {
    cJSON_AddItemToArray(arr, cJSON_CreateBool(relay_get(i)));
  }
}

/*
 * h_relay: khong co tham so -> chi doc trang thai. Co "n" thi phai co "on".
 * Relay la GPIO cua ESP32, ESP32 biet chinh xac trang thai nen tra luon.
 */
static bool h_relay(const cJSON *req, cJSON *resp) {
  const cJSON *n = get_item(req, "n");

  if (n == NULL) {
    add_relay_states(resp);
    return true;
  }

  bool on;

  // Doc trang thai relay luon duoc; DOI trang thai thi phai START truoc
  if (!require_armed(resp) || !get_bool(req, resp, "on", &on)) {
    return false;
  }

  if (cJSON_IsString(n) && n->valuestring != NULL &&
      strcasecmp(n->valuestring, "all") == 0) {
    for (int i = 0; i < RELAY_COUNT; i++) {
      relay_set(i, on);
    }
  } else if (cJSON_IsNumber(n) && n->valuedouble >= 1 &&
             n->valuedouble <= RELAY_COUNT &&
             n->valuedouble == floor(n->valuedouble)) {
    relay_set((int)n->valuedouble - 1, on);
  } else {
    return fail_param(resp, "invalid_parameter", "n");
  }

  add_relay_states(resp);
  return true;
}

/* ---- 6.9 io_input (I) va status (0x40 + 0x2E) ---- */

static esp_err_t fn_io_input(uint8_t id, void *ctx, cJSON *item,
                             const char **code_override) {
  uint32_t input = 0;
  esp_err_t err = ezservo_get_io_input(id, &input, SERVO_TIMEOUT_MS);

  if (err != ESP_OK) {
    return err;
  }

  cJSON_AddNumberToObject(item, "input", (double)input);
  cJSON_AddBoolToObject(item, "limit_plus", (input & EZSERVO_IN_LIMIT_PLUS) != 0);
  cJSON_AddBoolToObject(item, "limit_minus",
                        (input & EZSERVO_IN_LIMIT_MINUS) != 0);
  cJSON_AddBoolToObject(item, "origin", (input & EZSERVO_IN_ORIGIN) != 0);
  return ESP_OK;
}

static bool h_io_input(const cJSON *req, cJSON *resp) {
  uint8_t ids[SERVO_COUNT];
  int count;
  bool is_all;

  if (!get_ids(req, resp, false, ids, &count, &is_all)) {
    return false;
  }

  return run_for_ids(resp, ids, count, is_all, true, fn_io_input, NULL);
}

/*
 * fn_status: trang thai THAT cua driver. Chi ghi cac truong doc duoc;
 * doc 0x40 loi thi tra loi, khong tu doan.
 */
static esp_err_t fn_status(uint8_t id, void *ctx, cJSON *item,
                           const char **code_override) {
  uint32_t status = 0;
  esp_err_t err = ezservo_get_axis_status(id, &status, SERVO_TIMEOUT_MS);

  if (err != ESP_OK) {
    return err;
  }

  cJSON_AddBoolToObject(item, "servo_on", (status & EZSERVO_FLAG_SERVO_ON) != 0);
  cJSON_AddBoolToObject(item, "moving", (status & EZSERVO_FLAG_MOTIONING) != 0);
  cJSON_AddBoolToObject(item, "emg_stop", (status & EZSERVO_FLAG_EMG_STOP) != 0);
  cJSON_AddBoolToObject(item, "homing",
                        (status & EZSERVO_FLAG_ORIGIN_RETURNING) != 0 ||
                            robot_is_homing(id));
  cJSON_AddBoolToObject(item, "origin_sensor",
                        (status & EZSERVO_FLAG_ORIGIN_SENSOR) != 0);
  cJSON_AddBoolToObject(item, "origin_ok",
                        (status & EZSERVO_FLAG_ORIGIN_RET_OK) != 0);
  cJSON_AddBoolToObject(item, "limit_plus",
                        (status & EZSERVO_FLAG_HW_POS_LIMIT) != 0);
  cJSON_AddBoolToObject(item, "limit_minus",
                        (status & EZSERVO_FLAG_HW_NEG_LIMIT) != 0);

  // Alarm: doc loi thi bo qua truong nay (khong lam hong ca lenh status)
  uint8_t alarm = 0;

  if (ezservo_get_alarm_type(id, &alarm, SERVO_TIMEOUT_MS) == ESP_OK) {
    cJSON_AddNumberToObject(item, "alarm", alarm);
  }

  return ESP_OK;
}

static bool h_status(const cJSON *req, cJSON *resp) {
  uint8_t ids[SERVO_COUNT];
  int count;
  bool is_all;

  cJSON_AddBoolToObject(resp, "armed", s_armed);

  if (!get_ids(req, resp, true, ids, &count, &is_all)) {
    return false;
  }

  return run_for_ids(resp, ids, count, is_all, true, fn_status, NULL);
}

/* ---- 6.10 fk ---- */

static bool h_fk(const cJSON *req, cJSON *resp) {
  if (!add_pose(resp)) {
    return false;
  }

  // Goc lay tu lenh gan nhat da gui, KHONG doc encoder -> ghi ro nguon
  cJSON_AddStringToObject(resp, "source", "commanded");
  return true;
}

/* ============================================================================
 * [7] BANG LENH + DISPATCHER
 *
 * Them lenh moi: viet handler o tren + them 1 dong vao s_json_cmds[].
 * ============================================================================
 */

static const json_cmd_entry_t s_json_cmds[] = {
    {"ping", h_ping},
    {"start", h_start},
    {"servo", h_servo},
    {"move_joint", h_move_joint},
    {"move_xyz", h_move_xyz},
    {"stop", h_stop},
    {"estop", h_estop},
    {"home", h_home},
    {"jog", h_jog},
    {"set_zero", h_set_zero},
    {"alarm_reset", h_alarm_reset},
    {"relay", h_relay},
    {"io_input", h_io_input},
    {"status", h_status},
    {"fk", h_fk},
    {"go_home", h_go_home},
    {"traj_start", h_traj_start},
    {"traj_status", h_traj_status},
};

#define JSON_CMD_COUNT (sizeof(s_json_cmds) / sizeof(s_json_cmds[0]))

/*
 * reply_error: tra loi truoc khi co handler (JSON hong, thieu cmd, lenh la).
 * cmd = NULL -> "cmd":"".
 */
static void reply_error(const char *cmd, const cJSON *seq, const char *code) {
  cJSON *resp = cJSON_CreateObject();

  if (resp == NULL) {
    printf("\n{\"ok\":false,\"error\":\"no_memory\"}\n");
    return;
  }

  cJSON_AddBoolToObject(resp, "ok", false);
  cJSON_AddStringToObject(resp, "cmd", cmd != NULL ? cmd : "");

  if (cJSON_IsNumber(seq)) {
    cJSON_AddNumberToObject(resp, "seq", seq->valuedouble);
  }

  cJSON_AddStringToObject(resp, "error", code);
  cJSON_AddStringToObject(resp, "msg", error_message(code));
  json_send(resp);
  cJSON_Delete(resp);
}

void json_api_handle_line(const char *line) {
  s_json_seen = true;

  // --- 1. Parse ---
  cJSON *req = cJSON_Parse(line);

  if (req == NULL || !cJSON_IsObject(req)) {
    reply_error(NULL, NULL, "bad_json");
    cJSON_Delete(req);
    return;
  }

  const cJSON *seq = get_item(req, "seq");
  const cJSON *cmd = get_item(req, "cmd");

  if (!cJSON_IsString(cmd) || cmd->valuestring == NULL) {
    reply_error(NULL, seq, "missing_parameter");
    cJSON_Delete(req);
    return;
  }

  // --- 2. Tim lenh trong bang ---
  const json_cmd_entry_t *entry = NULL;

  for (size_t i = 0; i < JSON_CMD_COUNT; i++) {
    if (strcmp(cmd->valuestring, s_json_cmds[i].name) == 0) {
      entry = &s_json_cmds[i];
      break;
    }
  }

  if (entry == NULL) {
    reply_error(cmd->valuestring, seq, "unknown_command");
    cJSON_Delete(req);
    return;
  }

  // --- 3. Chay handler va tra loi ---
  cJSON *resp = cJSON_CreateObject();

  if (resp == NULL) {
    reply_error(entry->name, seq, "no_memory");
    cJSON_Delete(req);
    return;
  }

  cJSON_AddBoolToObject(resp, "ok", false);
  cJSON_AddStringToObject(resp, "cmd", entry->name);

  if (cJSON_IsNumber(seq)) {
    cJSON_AddNumberToObject(resp, "seq", seq->valuedouble);
  }

  bool ok = entry->handler(req, resp);

  cJSON_ReplaceItemInObjectCaseSensitive(resp, "ok",
                                         ok ? cJSON_CreateTrue()
                                            : cJSON_CreateFalse());
  json_send(resp);

  cJSON_Delete(resp);
  cJSON_Delete(req);
}

/* ============================================================================
 * [8] SU KIEN BAT DONG BO
 * ============================================================================
 */

/*
 * json_api_event_home_done: goi tu home_task (stack nho) nen in tay bang 1 lan
 * printf thay vi dung cJSON. reason / detail chi chua ky tu an toan.
 */
void json_api_event_home_done(uint8_t id, const char *reason,
                              const char *detail) {
  // Chua co Qt (JSON) dieu khien thi khong in, tranh nhieu cho nguoi go lenh
  if (!s_json_seen) {
    return;
  }

  bool reached = (reason != NULL) && strcmp(reason, "origin") == 0;

  if (detail != NULL) {
    printf("\n{\"event\":\"home_done\",\"id\":%u,\"result\":\"%s\","
           "\"ok\":%s,\"detail\":\"%s\"}\n",
           id, reason, reached ? "true" : "false", detail);
  } else {
    printf("\n{\"event\":\"home_done\",\"id\":%u,\"result\":\"%s\","
           "\"ok\":%s}\n",
           id, reason, reached ? "true" : "false");
  }

  fflush(stdout);
}

/*
 * json_api_event_traj_done: bao quy dao ket thuc. state = done | stopped |
 * error; reason / detail da la chuoi an toan (khong co dau nhay kep) - doi
 * ky tu la sang khoang trang de khong lam hong dong JSON.
 */
void json_api_event_traj_done(const char *state, const char *reason,
                              const char *detail) {
  if (!s_json_seen) {
    return;
  }

  char d[128];
  size_t n = 0;

  for (; detail != NULL && detail[n] != '\0' && n < sizeof(d) - 1; n++) {
    char c = detail[n];
    d[n] = (c == '"' || c == '\\' || (unsigned char)c < 0x20) ? ' ' : c;
  }

  d[n] = '\0';

  printf("\n{\"event\":\"traj_done\",\"state\":\"%s\",\"ok\":%s,"
         "\"reason\":\"%s\",\"why\":\"%s\"}\n",
         state, strcmp(state, "done") == 0 ? "true" : "false",
         reason != NULL ? reason : "", d);
  fflush(stdout);
}
