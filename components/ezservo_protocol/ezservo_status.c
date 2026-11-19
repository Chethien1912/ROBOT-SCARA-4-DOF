#include "ezservo_status.h"
#include "ezservo_def.h"
#include "ezservo_transport.h"
#include "ezservo_motion.h"

/*
 * Đọc số 32 bit từ data, byte thấp trước.
 * Ngược lại với put_u32_le bên ezservo_motion.c.
 */
static uint32_t get_u32_le(const uint8_t *buf)
{
    return (uint32_t)buf[0] |
           ((uint32_t)buf[1] << 8) |
           ((uint32_t)buf[2] << 16) |
           ((uint32_t)buf[3] << 24);
}

static void put_u32_le(uint8_t *buf, uint32_t value)
{
    buf[0] = (uint8_t)(value);
    buf[1] = (uint8_t)(value >> 8);
    buf[2] = (uint8_t)(value >> 16);
    buf[3] = (uint8_t)(value >> 24);
}

/* =====================================================
 * 0x22 - GetIOInput (manual tr. 16)
 *
 * Gửi  : 0 byte
 * Nhận : 1 byte Communication status + 4 byte Input status
 * ===================================================== */

esp_err_t ezservo_get_io_input(uint8_t slave_id, uint32_t *input, uint32_t timeout_ms)
{
    if (input == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t rx[4];
    size_t rx_len = 0;

    esp_err_t err = ezservo_send(slave_id,EZSERVO_CMD_GET_IO_INPUT,
                                 NULL, 0,
                                 rx, sizeof(rx), &rx_len,
                                 timeout_ms);

    if (err != ESP_OK)
    {
        return err;
    }

    if (rx_len != sizeof(rx))
    {
        return ESP_ERR_INVALID_RESPONSE;
    }

    *input = get_u32_le(rx);

    return ESP_OK;
}

/* =====================================================
 * 0x20 - SetIOOutput (manual tr. 15)
 *
 * Gửi  : 4 byte Set mask + 4 byte Clear mask
 * Nhận : 1 byte Communication status
 * ===================================================== */

 esp_err_t ezservo_set_io_output(uint8_t slave_id, uint32_t set_mask,
    uint32_t clear_mask, uint32_t timeout_ms)
{
uint8_t data[8];

put_u32_le(&data[0], set_mask);
put_u32_le(&data[4], clear_mask);

return ezservo_send(slave_id, EZSERVO_CMD_SET_IO_OUTPUT,
data, sizeof(data),
NULL, 0, NULL,
timeout_ms);
}


/* =====================================================
* 0x23 - GetIOOutput (manual tr. 16)
*
* Gửi  : 0 byte
* Nhận : 1 byte Communication status + 4 byte Output status
* ===================================================== */

esp_err_t ezservo_get_io_output(uint8_t slave_id, uint32_t *output, uint32_t timeout_ms)
{
if (output == NULL)
{
return ESP_ERR_INVALID_ARG;
}

uint8_t rx[4];
size_t rx_len = 0;

esp_err_t err = ezservo_send(slave_id, EZSERVO_CMD_GET_IO_OUTPUT,
     NULL, 0,
     rx, sizeof(rx), &rx_len,
     timeout_ms);

if (err != ESP_OK)
{
return err;
}

if (rx_len != sizeof(rx))
{
return ESP_ERR_INVALID_RESPONSE;
}

*output = get_u32_le(rx);

return ESP_OK;
}

/* =====================================================
 * 0x40 - GetAxisStatus (manual Communication tr. 34)
 *
 * Gửi  : 0 byte
 * Nhận : 1 byte Communication status + 4 byte Co trang thai truc
 * ===================================================== */

esp_err_t ezservo_get_axis_status(uint8_t slave_id, uint32_t *status, uint32_t timeout_ms)
{
    if (status == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t rx[4];
    size_t rx_len = 0;

    esp_err_t err = ezservo_send(slave_id, EZSERVO_CMD_GET_AXIS_STATUS,
                                 NULL, 0,
                                 rx, sizeof(rx), &rx_len,
                                 timeout_ms);

    if (err != ESP_OK)
    {
        return err;
    }

    if (rx_len != sizeof(rx))
    {
        return ESP_ERR_INVALID_RESPONSE;
    }

    *status = get_u32_le(rx);

    return ESP_OK;
}

/* =====================================================
 * 0x53 - GetActualPos (Communication Function manual tr. 25)
 *
 * Gui  : 0 byte
 * Nhan : 1 byte Communication status + 4 byte vi tri thuc [pulse] (co dau)
 * ===================================================== */

esp_err_t ezservo_get_actual_pos(uint8_t slave_id, int32_t *position, uint32_t timeout_ms)
{
    if (position == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t rx[4];
    size_t rx_len = 0;

    esp_err_t err = ezservo_send(slave_id, EZSERVO_CMD_GET_ACTUAL_POS,
                                 NULL, 0,
                                 rx, sizeof(rx), &rx_len,
                                 timeout_ms);

    if (err != ESP_OK)
    {
        return err;
    }

    if (rx_len != sizeof(rx))
    {
        return ESP_ERR_INVALID_RESPONSE;
    }

    *position = (int32_t)get_u32_le(rx);

    return ESP_OK;
}
