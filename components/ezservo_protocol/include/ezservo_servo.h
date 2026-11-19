#pragma once

#include <stdint.h>
#include <stdbool.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Bật / tắt servo (Frame type 0x2A)
 *
 * @param slave_id   ID driver
 * @param enable     true = ON, false = OFF
 * @param timeout_ms Thời gian chờ phản hồi
 */
esp_err_t ezservo_servo_enable(uint8_t slave_id, bool enable, uint32_t timeout_ms);
esp_err_t ezservo_servo_on(uint8_t slave_id, uint32_t timeout_ms);
esp_err_t ezservo_servo_off(uint8_t slave_id, uint32_t timeout_ms);

/**
 * @brief Reset trang thai Alarm hien tai (Frame type 0x2B, manual tr. 18)
 *
 * Tuong duong FAS_ServoAlarmReset. Sau khi reset, neu nguyen nhan gay
 * Alarm (vd cham Limit, qua tai...) van con thi Alarm se bao lai ngay.
 * Chi reset duoc khi Servo dang OFF (manual: "reset khi Servo OFF").
 */
esp_err_t ezservo_alarm_reset(uint8_t slave_id, uint32_t timeout_ms);

/**
 * @brief Doc loai Alarm hien tai (Frame type 0x2E, manual tr. 18)
 *
 * @param alarm_type Gia tri EZSERVO_ALARM_* trong ezservo_def.h
 *                   (0 = khong co Alarm)
 */
esp_err_t ezservo_get_alarm_type(uint8_t slave_id, uint8_t *alarm_type, uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif