#include "rs485_bus.h" /*Khai báo cấu hình và các hàm RS485*/

#include <stdbool.h>
#include <string.h>

#include "freertos/FreeRTOS.h" /*Các kiểu dữ liệu và chức năng nền tảng của FreeRTOS*/
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "esp_log.h" /*In log để theo dõi chương trình*/
#include "esp_check.h" /*Các macro hỗ trợ kiểm tra lỗi; trong đoạn code này chưa thấy sử dụng*/
#include "esp_rom_sys.h" /*Cung cấp esp_rom_delay_us() để tạo độ trễ tính bằng microsecond*/

static const char *TAG = "RS485_BUS";

#define RS485_DEFAULT_RX_BUFFER_SIZE    1024
#define RS485_DEFAULT_TX_BUFFER_SIZE    1024

static rs485_bus_config_t s_config; /*lưu cấu hình RS485 sau khi bạn gọi rs485_bus_init()*/

static SemaphoreHandle_t s_bus_mutex = NULL; /*là mutex bảo vệ bus, tránh nhiều task sử dụng đường truyền cùng lúc.*/

static bool s_initialized = false; /*cho biết thư viện đã khởi tạo thành công hay chưa.*/


/* =========================================================
 * KHÓA BUS
 * ========================================================= */

static esp_err_t rs485_lock(uint32_t timeout_ms)
{
    if (!s_initialized || s_bus_mutex == NULL)
    {
        return ESP_ERR_INVALID_STATE;
    }

    TickType_t ticks = pdMS_TO_TICKS(timeout_ms);

    if (xSemaphoreTake(s_bus_mutex, ticks) != pdTRUE)
    {
        return ESP_ERR_TIMEOUT;
    }

    return ESP_OK;
}


static void rs485_unlock(void)
{
    if (s_bus_mutex != NULL)
    {
        xSemaphoreGive(s_bus_mutex);
    }
}


/* =========================================================
 * ĐIỀU KHIỂN HƯỚNG TRUYỀN NHẬN
 * ========================================================= */
/*
 * Nếu de_re_gpio_num = -1:
 *     Module RS485 tự chuyển hướng TX/RX.
 *
 * Nếu có GPIO điều khiển:
 *     GPIO ở tx_enable_level: truyền.
 *     GPIO ở mức ngược lại: nhận.
 *
 * Ví dụ DE và /RE nối chung:
 *     HIGH -> TX
 *     LOW  -> RX
 */

static esp_err_t rs485_set_direction(bool transmit)
{
    // Không có GPIO điều khiển hướng
    if (s_config.de_re_gpio_num < 0)
    {
        return ESP_OK;
    }

    /*
     * Mạch RS485 tự thiết kế:
     *
     * GPIO = 0 -> Truyền (TX)
     * GPIO = 1 -> Nhận (RX)
     */

    int level;

    if (transmit)
    {
        // Chế độ truyền
        level = s_config.tx_enable_level;
    }
    else
    {
        // Chế độ nhận
        level = !s_config.tx_enable_level;
    }

    esp_err_t err = gpio_set_level(
        (gpio_num_t)s_config.de_re_gpio_num,
        level
    );

    if (err != ESP_OK)
    {
        ESP_LOGE(TAG,
                 "Khong the dieu khien GPIO RS485: %s",
                 esp_err_to_name(err));

        return err;
    }

    return ESP_OK;
}


/* =========================================================
 * GỬI DỮ LIỆU - HÀM NỘI BỘ
 * ========================================================= */

static esp_err_t rs485_write_internal(
    const uint8_t *data,
    size_t len,
    uint32_t timeout_ms)
{
    if (data == NULL || len == 0)
    {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t err;

    /*
     * Chuyển transceiver sang chế độ truyền.
     */
    err = rs485_set_direction(true);

    if (err != ESP_OK)
    {
        return err;
    }

    /*
     * Chờ transceiver ổn định trước khi gửi.
     */
    if (s_config.tx_settle_us > 0)
    {
        esp_rom_delay_us(s_config.tx_settle_us);
    }

    /*
     * Đưa dữ liệu vào UART TX.
     */
    int written = uart_write_bytes(
        s_config.uart_port,
        data,
        len
    );

    if (written < 0 || (size_t)written != len)
    {
        /*
         * Cố gắng chuyển về chế độ nhận trước khi trả lỗi.
         */
        (void)rs485_set_direction(false);

        return ESP_FAIL;
    }

    /*
     * Chờ UART gửi hết dữ liệu ra chân TX.
     *
     * Không được chuyển DE về RX ngay sau uart_write_bytes(),
     * vì lúc đó dữ liệu có thể vẫn còn trong FIFO UART.
     */
    err = uart_wait_tx_done(
        s_config.uart_port,
        pdMS_TO_TICKS(timeout_ms)
    );

    /*
     * Chuyển về chế độ nhận sau khi truyền hoàn tất.
     */
    esp_err_t direction_err = rs485_set_direction(false);

    if (s_config.rx_settle_us > 0)
    {
        esp_rom_delay_us(s_config.rx_settle_us);
    }

    if (err != ESP_OK)
    {
        return err;
    }

    if (direction_err != ESP_OK)
    {
        return direction_err;
    }

    return ESP_OK;
}


/* =========================================================
 * KHỞI TẠO RS485
 * ========================================================= */

esp_err_t rs485_bus_init(const rs485_bus_config_t *config)
{
    if (config == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    if (s_initialized)
    {
        ESP_LOGW(TAG, "RS485 da duoc khoi tao");

        return ESP_OK;
    }

    if (config->baud_rate == 0 ||
        config->tx_gpio_num < 0 ||
        config->rx_gpio_num < 0)
    {
        return ESP_ERR_INVALID_ARG;
    }

    s_config = *config;

    /*
     * Tạo mutex bảo vệ bus.
     */
    s_bus_mutex = xSemaphoreCreateMutex();

    if (s_bus_mutex == NULL)
    {
        ESP_LOGE(TAG, "Khong tao duoc mutex");

        return ESP_ERR_NO_MEM;
    }

    /*
     * Cấu hình chân DE/RE nếu sử dụng.
     */
    if (s_config.de_re_gpio_num >= 0)
    {
        gpio_config_t io_conf = {
            .pin_bit_mask =
                1ULL << s_config.de_re_gpio_num,

            .mode = GPIO_MODE_OUTPUT,

            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,

            .intr_type = GPIO_INTR_DISABLE
        };

        esp_err_t err = gpio_config(&io_conf);

        if (err != ESP_OK)
        {
            vSemaphoreDelete(s_bus_mutex);
            s_bus_mutex = NULL;

            return err;
        }

        /*
         * Ban đầu đặt transceiver ở chế độ nhận.
         */
        int rx_level = !s_config.tx_enable_level;

        err = gpio_set_level(
            (gpio_num_t)s_config.de_re_gpio_num,
            rx_level
        ) == ESP_OK ? ESP_OK : ESP_FAIL;

        if (err != ESP_OK)
        {
            vSemaphoreDelete(s_bus_mutex);
            s_bus_mutex = NULL;

            return err;
        }
    }

    /*
     * Cấu hình UART: 8 data bit, không parity, 1 stop bit.
     */
    uart_config_t uart_config = {
        .baud_rate = s_config.baud_rate,

        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,

        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,

        .source_clk = UART_SCLK_DEFAULT
    };

    esp_err_t err = uart_param_config(
        s_config.uart_port,
        &uart_config
    );

    if (err != ESP_OK)
    {
        goto init_error;
    }

    /*
     * Cấu hình chân UART.
     *
     * RTS không dùng ở đây vì DE/RE được điều khiển bằng GPIO
     * riêng hoặc do module tự chuyển hướng.
     */
    err = uart_set_pin(
        s_config.uart_port,
        s_config.tx_gpio_num,
        s_config.rx_gpio_num,
        UART_PIN_NO_CHANGE,
        UART_PIN_NO_CHANGE
    );

    if (err != ESP_OK)
    {
        goto init_error;
    }

    int rx_size = s_config.rx_buffer_size > 0
                    ? s_config.rx_buffer_size
                    : RS485_DEFAULT_RX_BUFFER_SIZE;

    int tx_size = s_config.tx_buffer_size > 0
                    ? s_config.tx_buffer_size
                    : RS485_DEFAULT_TX_BUFFER_SIZE;

    /*
     * Cài đặt driver UART.
     *
     * Không sử dụng UART event queue trong component này.
     */
    err = uart_driver_install(
        s_config.uart_port,
        rx_size,
        tx_size,
        0,
        NULL,
        0
    );

    if (err != ESP_OK)
    {
        goto init_error;
    }

    /*
     * Xóa dữ liệu RX cũ nếu có.
     */
    (void)uart_flush_input(s_config.uart_port);

    s_initialized = true;

    ESP_LOGI(TAG, "RS485 UART da khoi tao");
    ESP_LOGI(TAG, "UART port : %d", s_config.uart_port);
    ESP_LOGI(TAG, "Baud rate : %lu", (unsigned long)s_config.baud_rate);
    ESP_LOGI(TAG, "TX GPIO   : %d", s_config.tx_gpio_num);
    ESP_LOGI(TAG, "RX GPIO   : %d", s_config.rx_gpio_num);
    ESP_LOGI(TAG, "DE/RE GPIO: %d", s_config.de_re_gpio_num);

    return ESP_OK;


init_error:

    ESP_LOGE(TAG, "Khoi tao RS485 that bai: %s",
             esp_err_to_name(err));

    if (s_config.de_re_gpio_num >= 0)
    {
        gpio_reset_pin(
            (gpio_num_t)s_config.de_re_gpio_num
        );
    }

    vSemaphoreDelete(s_bus_mutex);
    s_bus_mutex = NULL;

    return err;
}


/* =========================================================
 * GỬI DỮ LIỆU
 * ========================================================= */

esp_err_t rs485_bus_write(
    const uint8_t *data,
    size_t len,
    uint32_t timeout_ms)
{
    if (!s_initialized)
    {
        return ESP_ERR_INVALID_STATE;
    }

    if (data == NULL || len == 0)
    {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t err = rs485_lock(timeout_ms);

    if (err != ESP_OK)
    {
        return err;
    }

    err = rs485_write_internal(
        data,
        len,
        timeout_ms
    );

    rs485_unlock();

    return err;
}


/* =========================================================
 * NHẬN DỮ LIỆU
 * ========================================================= */

static esp_err_t rs485_read_internal(
    uint8_t *buffer,
    size_t buffer_size,
    size_t *received_len,
    uint32_t timeout_ms)
{
    if (buffer == NULL ||
        buffer_size == 0 ||
        received_len == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    *received_len = 0;

    /*
     * Đảm bảo transceiver đang ở chế độ nhận.
     */
    esp_err_t err = rs485_set_direction(false);

    if (err != ESP_OK)
    {
        return err;
    }

    /*
     * Đọc dữ liệu UART.
     *
     * Hàm có thể trả về ít byte hơn buffer_size.
     * Timeout tính theo thời gian chờ của UART.
     */
    int len = uart_read_bytes(
        s_config.uart_port,
        buffer,
        buffer_size,
        pdMS_TO_TICKS(timeout_ms)
    );

    if (len < 0)
    {
        return ESP_FAIL;
    }

    *received_len = (size_t)len;

    return ESP_OK;
}


esp_err_t rs485_bus_read(
    uint8_t *buffer,
    size_t buffer_size,
    size_t *received_len,
    uint32_t timeout_ms)
{
    if (!s_initialized)
    {
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t err = rs485_lock(timeout_ms);

    if (err != ESP_OK)
    {
        return err;
    }

    err = rs485_read_internal(
        buffer,
        buffer_size,
        received_len,
        timeout_ms
    );

    rs485_unlock();

    return err;
}


/* =========================================================
 * GỬI VÀ NHẬN TRONG CÙNG MỘT GIAO DỊCH
 * ========================================================= */

esp_err_t rs485_bus_write_read(
    const uint8_t *tx_data,
    size_t tx_len,
    uint8_t *rx_buffer,
    size_t rx_buffer_size,
    size_t *rx_len,
    uint32_t timeout_ms)
{
    if (!s_initialized)
    {
        return ESP_ERR_INVALID_STATE;
    }

    if (tx_data == NULL ||
        tx_len == 0 ||
        rx_buffer == NULL ||
        rx_buffer_size == 0 ||
        rx_len == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    *rx_len = 0;

    /*
     * Khóa bus xuyên suốt cả quá trình gửi và nhận.
     */
    esp_err_t err = rs485_lock(timeout_ms);

    if (err != ESP_OK)
    {
        return err;
    }

    /*
     * Xóa dữ liệu cũ trước giao dịch mới để tránh nhầm
     * phản hồi cũ với phản hồi của lệnh hiện tại.
     */
    err = uart_flush_input(s_config.uart_port);

    if (err != ESP_OK)
    {
        goto finish;
    }

    /*
     * Gửi yêu cầu.
     */
    err = rs485_write_internal(
        tx_data,
        tx_len,
        timeout_ms
    );

    if (err != ESP_OK)
    {
        goto finish;
    }

    /*
     * Nhận phản hồi.
     */
    err = rs485_read_internal(
        rx_buffer,
        rx_buffer_size,
        rx_len,
        timeout_ms
    );

finish:

    rs485_unlock();

    return err;
}


/* =========================================================
 * XÓA BỘ ĐỆM RX
 * ========================================================= */

esp_err_t rs485_bus_flush_rx(void)
{
    if (!s_initialized)
    {
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t err = rs485_lock(1000);

    if (err != ESP_OK)
    {
        return err;
    }

    err = uart_flush_input(s_config.uart_port);

    rs485_unlock();

    return err;
}


/* =========================================================
 * GIẢI PHÓNG RS485
 * ========================================================= */

esp_err_t rs485_bus_deinit(void)
{
    if (!s_initialized)
    {
        return ESP_OK;
    }

    esp_err_t err = rs485_lock(1000);

    if (err != ESP_OK)
    {
        return err;
    }

    /*
     * Chuyển về chế độ nhận trước khi giải phóng.
     */
    (void)rs485_set_direction(false);

    esp_err_t uart_err = uart_driver_delete(
        s_config.uart_port
    );

    if (s_config.de_re_gpio_num >= 0)
    {
        (void)gpio_reset_pin(
            (gpio_num_t)s_config.de_re_gpio_num
        );
    }

    s_initialized = false;

    rs485_unlock();

    vSemaphoreDelete(s_bus_mutex);
    s_bus_mutex = NULL;

    ESP_LOGI(TAG, "RS485 da duoc giai phong");

    return uart_err;
}