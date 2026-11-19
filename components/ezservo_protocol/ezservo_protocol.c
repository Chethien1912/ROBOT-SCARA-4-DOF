#include "ezservo_protocol.h"
#include "rs485_bus.h"
#include "esp_log.h"

static const char *TAG = "EZSERVO";

esp_err_t ezservo_servo_enable(uint8_t slave_id, bool enable)
{
    // 1. Chon gia tri ON hoac OFF
    uint8_t servo_state = enable ? 1 : 0;

    // 2. Tao frame giao tiep theo tai lieu Ezi-SERVO
    // TODO: Bo sung header, ID, Frame Type, CRC va cac byte ket thuc.

    // 3. Gui frame qua RS485
    // TODO: Goi ham gui cua component rs485_bus.

    ESP_LOGI(TAG, "Servo ID=%u, state=%u",
             (unsigned int)slave_id,
             (unsigned int)servo_state);

    return ESP_OK;
}