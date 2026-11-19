#include "ezservo_param.h"
#include "ezservo_def.h"
#include "ezservo_transport.h"

/*
 * Ghi / đọc số 32 bit, byte thấp trước.
 * Cùng quy ước với put_u32_le / get_u32_le ở ezservo_motion.c / ezservo_status.c.
 */
static void put_u32_le(uint8_t *buf, uint32_t value)
{
    buf[0] = (uint8_t)(value);
    buf[1] = (uint8_t)(value >> 8);
    buf[2] = (uint8_t)(value >> 16);
    buf[3] = (uint8_t)(value >> 24);
}

static uint32_t get_u32_le(const uint8_t *buf)
{
    return (uint32_t)buf[0] |
           ((uint32_t)buf[1] << 8) |
           ((uint32_t)buf[2] << 16) |
           ((uint32_t)buf[3] << 24);
}

/* =====================================================
 * 0x12 - SetParameter (manual Communication tr. 13)
 *
 * Gửi  : 1 byte Số thứ tự tham số (0~38) + 4 byte Giá trị
 * Nhận : 1 byte Communication status
 * Ghi vào RAM, chưa lưu ROM.
 * ===================================================== */

esp_err_t ezservo_set_parameter(
    uint8_t slave_id,
    uint8_t param_no,
    int32_t value,
    uint32_t timeout_ms
)
{
    uint8_t data[5];

    data[0] = param_no;
    put_u32_le(&data[1], (uint32_t)value);

    return ezservo_send(slave_id, EZSERVO_CMD_SET_PARAMETER,
                        data, sizeof(data), NULL, 0, NULL, timeout_ms);
}

/* =====================================================
 * 0x13 - GetParameter (manual Communication tr. 14)
 *
 * Gửi  : 1 byte Số thứ tự tham số (0~38)
 * Nhận : 1 byte Communication status + 4 byte Giá trị
 * ===================================================== */

esp_err_t ezservo_get_parameter(
    uint8_t slave_id,
    uint8_t param_no,
    int32_t *value,
    uint32_t timeout_ms
)
{
    if (value == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t rx[4];
    size_t rx_len = 0;

    esp_err_t err = ezservo_send(slave_id, EZSERVO_CMD_GET_PARAMETER,
                                 &param_no, 1,
                                 rx, sizeof(rx), &rx_len, timeout_ms);

    if (err != ESP_OK)
    {
        return err;
    }

    if (rx_len != sizeof(rx))
    {
        return ESP_ERR_INVALID_RESPONSE;
    }

    *value = (int32_t)get_u32_le(rx);

    return ESP_OK;
}

/* =====================================================
 * 0x10 - SaveAllParameters (manual Communication tr. 13)
 *
 * Gửi  : 0 byte
 * Nhận : 1 byte Communication status
 * Lưu toàn bộ tham số (SetParameter) và IO Assign Map đang ở
 * RAM xuống ROM. Ghi ROM chậm hơn lệnh thường, cần timeout_ms lớn.
 * ===================================================== */

esp_err_t ezservo_save_all_parameters(uint8_t slave_id, uint32_t timeout_ms)
{
    return ezservo_send(slave_id, EZSERVO_CMD_SAVE_ALL_PARAMETERS,
                        NULL, 0, NULL, 0, NULL, timeout_ms);
}
