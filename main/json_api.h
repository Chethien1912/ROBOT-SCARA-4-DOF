/* ============================================================================
 * json_api.h - GIAO TIEP JSON GIUA QT (UI) VA ESP32
 *
 * Moi yeu cau / phan hoi la 1 dong JSON ket thuc bang '\n'.
 * Chi tiet lenh: xem dau file json_api.c.
 * ============================================================================
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * json_api_handle_line: xu ly 1 dong JSON (bat dau bang '{'), tra phan hoi
 * bang 1 dong JSON ra console. Goi tu handle_command() trong main.c.
 */
void json_api_handle_line(const char *line);

/*
 * json_api_seen: true sau khi da nhan it nhat 1 dong JSON.
 * read_line() dung de bo dau nhac "> " khi Qt dang dieu khien.
 */
bool json_api_seen(void);

/*
 * json_api_event_home_done: bao UI la tim Home da KET THUC (khong doi hoi
 * yeu cau truoc). Goi tu home_task.
 *   reason: origin | stopped | start_failed | io_error | limit_stuck |
 *           reverse_rejected
 *   detail: NULL hoac ten loi ESP (chi ky tu an toan trong JSON)
 */
void json_api_event_home_done(uint8_t id, const char *reason,
                              const char *detail);

/*
 * json_api_event_traj_done: bao UI quy dao bac 5 da KET THUC.
 *   state: done | stopped | error ; reason: ma loi (rong khi done)
 */
void json_api_event_traj_done(const char *state, const char *reason,
                              const char *detail);

#ifdef __cplusplus
}
#endif
