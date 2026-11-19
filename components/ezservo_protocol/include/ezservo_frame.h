#pragma once

#include <stdint.h>
#include <stddef.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

// Data tối đa của 1 lệnh (manual tr. 8: 0 ~ 248 byte)
#define EZSERVO_FRAME_MAX_DATA_LEN    248

// Frame data thô: Slave ID + Frame type + Data + CRC(2)
#define EZSERVO_FRAME_RAW_MAX_LEN     (2 + EZSERVO_FRAME_MAX_DATA_LEN + 2)

// Khung hoàn chỉnh: Header(2) + frame data sau stuffing + Tail(2)
// Trường hợp xấu nhất mọi byte đều là 0xAA nên nhân 2
#define EZSERVO_FRAME_MAX_LEN         (2 + 2 * EZSERVO_FRAME_RAW_MAX_LEN + 2)

typedef struct
{
    uint8_t slave_id;                           // Địa chỉ driver
    uint8_t frame_type;                         // Mã lệnh
    uint8_t data[EZSERVO_FRAME_MAX_DATA_LEN];   // Data riêng của lệnh
    size_t  data_len;                           // Số byte data
} ezservo_frame_t;

/**
 * @brief Gom Header + Frame Data + Tail thành khung hoàn chỉnh.
 */
esp_err_t ezservo_frame_pack(
    const ezservo_frame_t *frame,
    uint8_t *out,
    size_t out_size,
    size_t *out_len
);

/**
 * @brief Tách khung nhận được thành frame data, bỏ stuffing, kiểm tra CRC.
 */
esp_err_t ezservo_frame_unpack(
    const uint8_t *in,
    size_t in_len,
    ezservo_frame_t *frame
);

#ifdef __cplusplus
}
#endif