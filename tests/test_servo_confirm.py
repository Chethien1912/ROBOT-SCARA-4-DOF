"""Run the production confirmation function with a fake clock and driver.

Only the function is compiled, so these regression tests need neither ESP-IDF
nor physical hardware. The Qt integration tests live under GUI/SCARA-ROBOT/tests.
Run: python3 tests/test_servo_confirm.py
"""
import pathlib
import subprocess
import tempfile

ROOT = pathlib.Path(__file__).resolve().parents[1]
source = (ROOT / "main/json_api.c").read_text()
begin = source.index("static esp_err_t servo_confirm(")
end = source.index("static esp_err_t fn_servo(", begin)
function = source[begin:end]

HARNESS = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
typedef uint32_t TickType_t;
typedef int esp_err_t;
#define ESP_OK 0
#define ESP_ERR_TIMEOUT 1
#define ESP_ERR_INVALID_STATE 2
#define SERVO_TIMEOUT_MS 200
#define EZSERVO_FLAG_SERVO_ON 0x00100000
#define pdMS_TO_TICKS(ms) ((TickType_t)((ms) / TICK_MS))
#define pdTICKS_TO_MS(ticks) ((ticks) * TICK_MS)
static TickType_t now, origin;
static int mode, calls;
static TickType_t xTaskGetTickCount(void) { return now; }
static void vTaskDelay(TickType_t ticks) { assert(ticks > 0); now += ticks; }
static esp_err_t ezservo_get_axis_status(uint8_t id, uint32_t *status,
                                        uint32_t timeout_ms) {
  assert(id == 1 && timeout_ms > 0 && timeout_ms <= SERVO_TIMEOUT_MS);
  unsigned elapsed = pdTICKS_TO_MS((TickType_t)(now - origin));
  assert(elapsed + timeout_ms <= 1500);
  ++calls;
  if (mode == 3 || (mode == 4 && calls == 1) || (mode == 5 && elapsed >= 1200)) {
    now += pdMS_TO_TICKS(timeout_ms);
    return ESP_ERR_TIMEOUT;
  }
  *status = ((mode == 0 || mode == 4) && elapsed >= 400) ||
            (mode == 1 && elapsed < 300) ? EZSERVO_FLAG_SERVO_ON : 0;
  return ESP_OK;
}
"""

CASES = r"""
static void run_case(int scenario, bool want_on, esp_err_t expected,
                     bool expected_valid, unsigned expected_ms,
                     TickType_t start) {
  mode = scenario; calls = 0; now = origin = start;
  bool actual = true, valid = true;
  assert(servo_confirm(1, want_on, &actual, &valid) == expected);
  assert(valid == expected_valid);
  assert(pdTICKS_TO_MS((TickType_t)(now - origin)) == expected_ms);
  if (expected == ESP_OK) assert(actual == want_on);
  if (expected == ESP_ERR_INVALID_STATE) assert(!actual);
  assert(calls > 0 && calls <= 31);
}
int main(void) {
  run_case(0, true, ESP_OK, true, 400, 0);           // delayed ON, one command
  run_case(1, false, ESP_OK, true, 300, 0);         // delayed OFF
  run_case(2, true, ESP_ERR_INVALID_STATE, true, 1500, 0);
  run_case(3, true, ESP_ERR_TIMEOUT, false, 1500, 0);
  run_case(4, true, ESP_OK, true, 400, 0);          // transient read failure
  run_case(5, true, ESP_ERR_TIMEOUT, false, 1500, 0); // do not reuse stale OFF
  run_case(0, true, ESP_OK, true, 400, UINT32_MAX - 10); // tick wraparound
  puts("7 servo confirmation scenarios passed");
}
"""

with tempfile.TemporaryDirectory(prefix="servo-confirm-") as tmp:
    c_file = pathlib.Path(tmp) / "confirm.c"
    c_file.write_text(HARNESS + function + CASES)
    for tick_ms in (1, 10):
        binary = str(pathlib.Path(tmp) / f"confirm-{tick_ms}")
        subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror",
                        f"-DTICK_MS={tick_ms}", str(c_file), "-o", binary], check=True)
        subprocess.run([binary], check=True)
