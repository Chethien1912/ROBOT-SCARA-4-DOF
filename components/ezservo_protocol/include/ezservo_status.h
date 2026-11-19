#pragma once

#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Đọc trạng thái chân input (Frame type 0x22)
 *
 * @param slave_id   ID driver
 * @param input      Giá trị 32 bit, mỗi bit 1 chân (manual 2.2.4)
 * @param timeout_ms Thời gian chờ phản hồi
 */
esp_err_t ezservo_get_io_input(uint8_t slave_id, uint32_t *input, uint32_t timeout_ms);



/**
 * @brief Bật / tắt ngõ ra (Frame type 0x20)
 *
 * Chỉ User OUT 0~8 (bit 15~23) điều khiển được (manual 2.2.3).
 *
 * @param set_mask   Bit = 1 -> ON
 * @param clear_mask Bit = 1 -> OFF
 */
 esp_err_t ezservo_set_io_output(uint8_t slave_id, uint32_t set_mask,
    uint32_t clear_mask, uint32_t timeout_ms);

/**
* @brief Đọc trạng thái ngõ ra (Frame type 0x23)
*
* @param output Giá trị 32 bit, mỗi bit 1 tín hiệu (manual 2.2.3)
*/
esp_err_t ezservo_get_io_output(uint8_t slave_id, uint32_t *output, uint32_t timeout_ms);

/**
 * @brief Đọc cờ trạng thái trục (Frame type 0x40, manual Communication tr. 34)
 *
 * Các bit EZSERVO_FLAG_* trong ezservo_def.h (vd EZSERVO_FLAG_ORIGIN_RET_OK).
 */
esp_err_t ezservo_get_axis_status(uint8_t slave_id, uint32_t *status, uint32_t timeout_ms);
/**
 * @brief Doc vi tri THUC [pulse] (Frame type 0x53, FAS_GetActualPos, Comm. manual tr. 25)
 *
 * Nhan: 1 byte Communication status + 4 byte vi tri co dau.
 * Cung goc toa do voi lenh 0x34 (lenh Z / 0x56 dat goc = 0).
 */
esp_err_t ezservo_get_actual_pos(uint8_t slave_id, int32_t *position, uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif