#pragma once

#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Ghi 1 tham số vào RAM của driver (Frame type 0x12, manual Communication tr. 13)
 *
 * Giá trị chỉ ở RAM, mất điện là mất. Muốn giữ lại sau khi tắt nguồn
 * phải gọi thêm ezservo_save_all_parameters().
 *
 * @param slave_id   ID driver (0 ~ 15)
 * @param param_no   Số thứ tự tham số (0 ~ 38), KHÔNG phải frame type
 * @param value      Giá trị tham số, 4 byte có dấu
 * @param timeout_ms Thời gian chờ phản hồi
 */
esp_err_t ezservo_set_parameter(
    uint8_t slave_id,
    uint8_t param_no,
    int32_t value,
    uint32_t timeout_ms
);

/**
 * @brief Đọc 1 tham số từ RAM của driver (Frame type 0x13, manual Communication tr. 14)
 *
 * @param param_no Số thứ tự tham số (0 ~ 38), KHÔNG phải frame type
 * @param value    Nơi ghi kết quả đọc được
 */
esp_err_t ezservo_get_parameter(
    uint8_t slave_id,
    uint8_t param_no,
    int32_t *value,
    uint32_t timeout_ms
);

/**
 * @brief Lưu toàn bộ tham số đang ở RAM xuống ROM (Frame type 0x10, manual Communication tr. 13)
 *
 * Ghi ROM mất nhiều thời gian hơn lệnh thường, nên truyền timeout_ms
 * đủ lớn (ví dụ 1000), không dùng chung SERVO_TIMEOUT_MS 200ms của
 * các lệnh chạy/đọc IO.
 */
esp_err_t ezservo_save_all_parameters(uint8_t slave_id, uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif
