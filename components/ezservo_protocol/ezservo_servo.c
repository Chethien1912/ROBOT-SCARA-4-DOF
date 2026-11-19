#include "ezservo_servo.h"
#include "ezservo_def.h"
#include "ezservo_transport.h"


/* =====================================================
 * 0x2A - ServoEnable (manual tr. 18)
 *
 * Gửi  : 1 byte (0: OFF, 1: ON)
 * Nhận : 1 byte Communication status
 * ===================================================== */

esp_err_t ezservo_servo_enable(uint8_t slave_id, bool enable, uint32_t timeout_ms)
{
    uint8_t data = enable ? EZSERVO_SERVO_ON : EZSERVO_SERVO_OFF;

    return ezservo_send(slave_id, EZSERVO_CMD_SERVO_ENABLE,
                        &data, 1, NULL, 0, NULL, timeout_ms);
}


esp_err_t ezservo_servo_on(uint8_t slave_id, uint32_t timeout_ms)
{
    return ezservo_servo_enable(slave_id, true, timeout_ms);
}


esp_err_t ezservo_servo_off(uint8_t slave_id, uint32_t timeout_ms)
{
    return ezservo_servo_enable(slave_id, false, timeout_ms);
}


/* =====================================================
 * 0x2B - ServoAlarmReset (manual tr. 18)
 *
 * Gửi  : 0 byte
 * Nhận : 1 byte Communication status
 * Chi chay duoc khi Servo dang OFF, neu khong driver tra ve
 * EZSERVO_COMM_RESET_FAIL (0x86, FMP_RESETFAIL).
 * ===================================================== */

esp_err_t ezservo_alarm_reset(uint8_t slave_id, uint32_t timeout_ms)
{
    return ezservo_send(slave_id, EZSERVO_CMD_ALARM_RESET,
                        NULL, 0, NULL, 0, NULL, timeout_ms);
}


/* =====================================================
 * 0x2E - GetAlarmType (manual tr. 18)
 *
 * Gửi  : 0 byte
 * Nhận : 1 byte Communication status + 1 byte Loai Alarm
 * ===================================================== */

esp_err_t ezservo_get_alarm_type(uint8_t slave_id, uint8_t *alarm_type, uint32_t timeout_ms)
{
    if (alarm_type == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t rx[1];
    size_t rx_len = 0;

    esp_err_t err = ezservo_send(slave_id, EZSERVO_CMD_GET_ALARM_TYPE,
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

    *alarm_type = rx[0];

    return ESP_OK;
}