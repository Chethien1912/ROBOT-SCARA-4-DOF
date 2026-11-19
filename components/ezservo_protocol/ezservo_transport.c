#include "ezservo_transport.h"
#include "ezservo_def.h"
#include "rs485_bus.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "esp_log.h"

static const char *TAG = "EZSERVO";


/* =====================================================
 * NHẬN 1 KHUNG PHẢN HỒI
 *
 * Đọc từng byte, dừng ngay khi nhận đủ Header ... Tail,
 * không phải chờ hết timeout.
 * ===================================================== */

static esp_err_t ezservo_receive(
    uint8_t *buf,
    size_t size,
    size_t *len,
    ezservo_frame_t *response,
    uint32_t timeout_ms
)
{
    TickType_t start = xTaskGetTickCount();
    TickType_t limit = pdMS_TO_TICKS(timeout_ms);

    *len = 0;

    while (*len < size)
    {
        TickType_t elapsed = xTaskGetTickCount() - start;

        if (elapsed >= limit)
        {
            break;
        }

        uint32_t remain_ms = pdTICKS_TO_MS(limit - elapsed);

        if (remain_ms == 0)
        {
            remain_ms = 1;
        }

        size_t got = 0;

        esp_err_t err = rs485_bus_read(&buf[*len], 1, &got, remain_ms);

        if (err != ESP_OK)
        {
            return err;
        }

        if (got == 0)
        {
            break;
        }

        *len += got;

        /*
         * ESP_ERR_NOT_FOUND    : chưa thấy Header
         * ESP_ERR_INVALID_SIZE : chưa tới Tail
         * Hai trường hợp này đọc tiếp, lỗi khác thì dừng.
         */
        err = ezservo_frame_unpack(buf, *len, response);

        if (err == ESP_OK)
        {
            return ESP_OK;
        }

        if (err != ESP_ERR_NOT_FOUND && err != ESP_ERR_INVALID_SIZE)
        {
            return err;
        }
    }

    return (*len == 0) ? ESP_ERR_TIMEOUT : ESP_ERR_INVALID_SIZE;
}


/* =====================================================
 * KHÓA CẢ GIAO DỊCH (gửi + nhận)
 *
 * Mutex trong rs485_bus chỉ khóa từng thao tác write / read / flush riêng lẻ.
 * Nếu 2 task cùng gọi ezservo_transact() (vd lệnh gõ trên monitor và task canh
 * Limit / tìm Home) thì flush_rx của task này xóa mất phản hồi của task kia,
 * hoặc 2 khung gửi chồng nhau -> "driver khong phan hoi" / "phan hoi sai khung"
 * sai ID. Mutex này giữ trọn 1 giao dịch (flush -> gửi -> nhận) cho 1 task.
 * Không đổi API ezservo_*.
 * ===================================================== */

static StaticSemaphore_t s_txn_mutex_buf;
/* Ma communication status cuoi cung khac 0 (driver tu choi) va so lan tu choi */
static volatile uint8_t s_last_status = 0;
static volatile uint32_t s_reject_count = 0;
static volatile bool s_quiet_reject = false;

uint8_t ezservo_last_status(void) { return s_last_status; }

uint32_t ezservo_reject_count(void) { return s_reject_count; }

void ezservo_set_quiet_reject(bool quiet) { s_quiet_reject = quiet; }

static SemaphoreHandle_t s_txn_mutex = NULL;
static portMUX_TYPE s_txn_init_lock = portMUX_INITIALIZER_UNLOCKED;

static SemaphoreHandle_t ezservo_txn_mutex(void)
{
    if (s_txn_mutex == NULL)
    {
        taskENTER_CRITICAL(&s_txn_init_lock);

        if (s_txn_mutex == NULL)
        {
            s_txn_mutex = xSemaphoreCreateMutexStatic(&s_txn_mutex_buf);
        }

        taskEXIT_CRITICAL(&s_txn_init_lock);
    }

    return s_txn_mutex;
}

/* =====================================================
 * GIAO DỊCH 1 LỆNH
 * ===================================================== */

static esp_err_t ezservo_transact_locked(
    const ezservo_frame_t *request,
    ezservo_frame_t *response,
    uint32_t timeout_ms
)
{
    if (request == NULL || response == NULL ||
        request->slave_id > EZSERVO_SLAVE_ID_MAX)
    {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t tx_buf[EZSERVO_FRAME_MAX_LEN];
    uint8_t rx_buf[EZSERVO_FRAME_MAX_LEN];
    size_t tx_len = 0;
    size_t rx_len = 0;

    /*
     * Bước 1: Gom khung
     */
    esp_err_t err = ezservo_frame_pack(request, tx_buf, sizeof(tx_buf), &tx_len);

    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "ID %u: gom khung that bai: %s",
                 request->slave_id, esp_err_to_name(err));
        return err;
    }

    ESP_LOG_BUFFER_HEX_LEVEL(TAG, tx_buf, tx_len, ESP_LOG_DEBUG);

    /*
     * Bước 2: Xóa dữ liệu cũ rồi gửi lệnh
     */
    (void)rs485_bus_flush_rx();

    err = rs485_bus_write(tx_buf, tx_len, timeout_ms);

    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "ID %u: RS485 gui loi: %s",
                 request->slave_id, esp_err_to_name(err));
        return err;
    }

    /*
     * Bước 3: Nhận và tách khung phản hồi
     */
    err = ezservo_receive(rx_buf, sizeof(rx_buf), &rx_len, response, timeout_ms);

    if (rx_len > 0)
    {
        ESP_LOG_BUFFER_HEX_LEVEL(TAG, rx_buf, rx_len, ESP_LOG_DEBUG);
    }

    if (err == ESP_ERR_TIMEOUT)
    {
        ESP_LOGE(TAG, "ID %u: driver khong phan hoi", request->slave_id);
        return err;
    }

    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "ID %u: phan hoi sai khung: %s",
                 request->slave_id, esp_err_to_name(err));
        return err;
    }

    /*
     * Bước 4: Slave ID và Frame type phải giống lệnh gửi (manual tr. 12)
     */
    if (response->slave_id != request->slave_id ||
        response->frame_type != request->frame_type)
    {
        ESP_LOGE(TAG, "ID %u: phan hoi sai ID/Frame type", request->slave_id);
        return ESP_ERR_INVALID_RESPONSE;
    }

    /*
     * Bước 5: Byte data đầu tiên là communication status
     */
    if (response->data_len < 1)
    {
        return ESP_ERR_INVALID_RESPONSE;
    }

    if (response->data[0] != EZSERVO_COMM_OK)
    {
        s_last_status = response->data[0];
        s_reject_count++;

        /* Che do yen lang: vong quy dao tu ghi nhan loi (in qua UART lam tre chu ky) */
        if (!s_quiet_reject)
        {
            ESP_LOGE(TAG, "ID %u: driver bao loi, frame 0x%02X, status 0x%02X",
                     request->slave_id, request->frame_type, response->data[0]);
        }

        return ESP_FAIL;
    }

    return ESP_OK;
}
esp_err_t ezservo_transact(
    const ezservo_frame_t *request,
    ezservo_frame_t *response,
    uint32_t timeout_ms
)
{
    SemaphoreHandle_t mutex = ezservo_txn_mutex();

    /* Chờ task khác xong giao dịch của nó (tối đa 1 giao dịch ~ 2 x timeout) */
    if (xSemaphoreTake(mutex, pdMS_TO_TICKS(timeout_ms * 5 + 50)) != pdTRUE)
    {
        ESP_LOGE(TAG, "RS485 ban, khong lay duoc quyen giao dich");
        return ESP_ERR_TIMEOUT;
    }

    esp_err_t err = ezservo_transact_locked(request, response, timeout_ms);

    xSemaphoreGive(mutex);

    return err;
}


/* =====================================================
 * GỬI 1 LỆNH: ID + FRAME TYPE + DATA
 * ===================================================== */

 esp_err_t ezservo_send(
    uint8_t slave_id,
    uint8_t frame_type,
    const uint8_t *tx_data,
    size_t tx_len,
    uint8_t *rx_data,
    size_t rx_size,
    size_t *rx_len,
    uint32_t timeout_ms
)
{
    if (rx_len != NULL)
    {
        *rx_len = 0;
    }

    if (tx_len > EZSERVO_FRAME_MAX_DATA_LEN || (tx_len > 0 && tx_data == NULL))
    {
        return ESP_ERR_INVALID_ARG;
    }

    ezservo_frame_t request = {
        .slave_id   = slave_id,
        .frame_type = frame_type,
        .data_len   = tx_len
    };

    if (tx_len > 0)
    {
        memcpy(request.data, tx_data, tx_len);
    }

    ezservo_frame_t response;

    esp_err_t err = ezservo_transact(&request, &response, timeout_ms);

    if (err != ESP_OK)
    {
        return err;
    }

    /*
     * response.data[0] là communication status, đã kiểm tra trong transact.
     * Trả về phần data phía sau.
     */
    size_t data_len = response.data_len - 1;

    if (rx_data == NULL || rx_len == NULL)
    {
        return ESP_OK;
    }

    if (data_len > rx_size)
    {
        return ESP_ERR_INVALID_SIZE;
    }

    memcpy(rx_data, &response.data[1], data_len);
    *rx_len = data_len;

    return ESP_OK;
}
