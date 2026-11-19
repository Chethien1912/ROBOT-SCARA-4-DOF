#pragma once

#include <stdint.h>
#include <stddef.h>

#include "esp_err.h"
#include "driver/uart.h"
#include "driver/gpio.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Cấu hình bus RS485.
 */
typedef struct
{
    uart_port_t uart_port;          // UART sử dụng

    int tx_gpio_num;                // Chân TX ESP32
    int rx_gpio_num;                // Chân RX ESP32

    int de_re_gpio_num;             // Chân điều khiển DE/RE
                                    // -1 nếu module tự chuyển hướng

    int tx_enable_level;            // Mức GPIO để truyền
                                    // Thường là 1 nếu DE và /RE nối chung

    uint32_t baud_rate;             // Baud rate

    int rx_buffer_size;             // Kích thước bộ đệm RX
    int tx_buffer_size;             // Kích thước bộ đệm TX

    uint32_t tx_settle_us;          // Thời gian chờ sau khi bật chế độ TX
    uint32_t rx_settle_us;          // Thời gian chờ sau khi chuyển về RX

} rs485_bus_config_t;


/**
 * @brief Khởi tạo UART và bus RS485.
 */
esp_err_t rs485_bus_init(const rs485_bus_config_t *config);

/**
 * @brief Gửi dữ liệu qua RS485.
 *
 * @param data Dữ liệu cần gửi.
 * @param len Số byte cần gửi.
 * @param timeout_ms Thời gian chờ gửi hoàn tất.
 */
esp_err_t rs485_bus_write(
    const uint8_t *data,
    size_t len,
    uint32_t timeout_ms
);


/**
 * @brief Đọc dữ liệu từ RS485.
 *
 * Hàm chờ dữ liệu đầu tiên đến khi hết timeout.
 * Khi đã có dữ liệu, hàm trả về số byte thực tế đọc được.
 *
 * @param buffer Bộ đệm nhận.
 * @param buffer_size Dung lượng bộ đệm.
 * @param received_len Số byte nhận được.
 * @param timeout_ms Thời gian chờ nhận dữ liệu.
 */
esp_err_t rs485_bus_read(
    uint8_t *buffer,
    size_t buffer_size,
    size_t *received_len,
    uint32_t timeout_ms
);


/**
 * @brief Gửi yêu cầu và nhận phản hồi trong cùng một giao dịch.
 *
 * Hàm giữ khóa bus từ lúc gửi cho đến khi nhận xong hoặc timeout.
 * Các task khác không thể chen ngang giao dịch này.
 *
 * @param tx_data Dữ liệu gửi.
 * @param tx_len Số byte gửi.
 * @param rx_buffer Bộ đệm nhận.
 * @param rx_buffer_size Dung lượng bộ đệm nhận.
 * @param rx_len Số byte thực tế nhận được.
 * @param timeout_ms Thời gian chờ nhận phản hồi.
 */
esp_err_t rs485_bus_write_read(
    const uint8_t *tx_data,
    size_t tx_len,
    uint8_t *rx_buffer,
    size_t rx_buffer_size,
    size_t *rx_len,
    uint32_t timeout_ms
);


/**
 * @brief Xóa dữ liệu RX đang tồn đọng.
 */
esp_err_t rs485_bus_flush_rx(void);


/**
 * @brief Giải phóng tài nguyên RS485.
 */
esp_err_t rs485_bus_deinit(void);

#ifdef __cplusplus
}
#endif