#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "ezservo_frame.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Communication status (byte dau cua phan hoi) CUOI CUNG khac 0x00.
 *        Dung de biet ma that (vd 0x85) khi API chi tra ESP_FAIL.
 *        Chi la gia tri toan cuc "moi nhat": doc ngay sau lenh vua bi tu choi.
 */
uint8_t ezservo_last_status(void);

/** @brief Tong so phan hoi bi driver tu choi (status != 0) tu luc khoi dong. */
uint32_t ezservo_reject_count(void);

/**
 * @brief true: KHONG in ESP_LOGE cho moi lan driver tu choi (van dem + luu status).
 *        Dung trong vong quy dao de UART khong lam tre chu ky; nho tat lai khi xong.
 */
void ezservo_set_quiet_reject(bool quiet);

/**
 * @brief Gửi 1 lệnh và nhận phản hồi.
 *
 * Mọi lệnh chức năng đều đi qua hàm này:
 *   frame data -> gom khung -> RS485 -> tách phản hồi -> kiểm tra
 *
 * @param request    Frame data của lệnh
 * @param response   Frame data phản hồi (data[0] là communication status)
 * @param timeout_ms Thời gian chờ phản hồi
 */
esp_err_t ezservo_transact(
    const ezservo_frame_t *request,
    ezservo_frame_t *response,
    uint32_t timeout_ms
);

/**
 * @brief Gửi 1 lệnh bất kỳ: ID + Frame type + Data.
 *
 * @param slave_id   ID driver (0 ~ 15)
 * @param frame_type Mã lệnh trong manual (vd 0x2A)
 * @param tx_data    Data gửi đi (NULL nếu lệnh 0 byte)
 * @param tx_len     Số byte data gửi
 * @param rx_data    Bộ đệm nhận data phản hồi, đã bỏ byte status (có thể NULL)
 * @param rx_size    Kích thước rx_data
 * @param rx_len     Số byte data phản hồi nhận được (có thể NULL)
 * @param timeout_ms Thời gian chờ phản hồi
 */
 esp_err_t ezservo_send(
    uint8_t slave_id,
    uint8_t frame_type,
    const uint8_t *tx_data,
    size_t tx_len,
    uint8_t *rx_data,
    size_t rx_size,
    size_t *rx_len,
    uint32_t timeout_ms
);
#ifdef __cplusplus
}
#endif