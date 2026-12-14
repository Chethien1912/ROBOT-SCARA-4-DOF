#pragma once

#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Chạy tuyệt đối (Frame type 0x34)
 *
 * @param slave_id   Địa chỉ driver
 * @param abs_pos    Vị trí tuyệt đối [pulse]
 * @param speed_pps  Tốc độ chạy [pps]
 * @param timeout_ms Thời gian chờ phản hồi
 */
esp_err_t ezservo_move_abs_pos(
    uint8_t slave_id,
    int32_t abs_pos,
    uint32_t speed_pps,
    uint32_t timeout_ms
);

/**
 * @brief Chạy tuyệt đối có thời gian tăng/giảm tốc tùy chọn (Frame type 0x80)
 *
 * Giống ezservo_move_abs_pos nhưng thời gian tăng tốc / giảm tốc [ms] lấy
 * từ tham số của lệnh thay vì Axis Acc/Dec Time lưu trong driver.
 *
 * @param acc_ms  1 ~ 9999. Giới hạn trên còn phụ thuộc tốc độ (manual Text,
 *                parameter 3), vd 10000 pps -> tối đa 356 ms.
 * @param dec_ms  1 ~ 9999, giống acc_ms
 */
esp_err_t ezservo_move_abs_pos_ex(
    uint8_t slave_id,
    int32_t abs_pos,
    uint32_t speed_pps,
    uint16_t acc_ms,
    uint16_t dec_ms,
    uint32_t timeout_ms
);

/**
 * @brief Chạy tương đối (Frame type 0x35)
 *
 * @param slave_id   Địa chỉ driver
 * @param inc_pos    Quãng đường tương đối [pulse], âm = chạy ngược
 * @param speed_pps  Tốc độ chạy [pps]
 * @param timeout_ms Thời gian chờ phản hồi
 */
esp_err_t ezservo_move_inc_pos(
    uint8_t slave_id,
    int32_t inc_pos,
    uint32_t speed_pps,
    uint32_t timeout_ms
);

/**
 * @brief Đặt vị trí lệnh và vị trí thực tế về 0 (Frame type 0x56)
 */
 esp_err_t ezservo_clear_position(uint8_t slave_id, uint32_t timeout_ms);


/**
 * @brief Dừng motor có giảm tốc (Frame type 0x31)
 */
esp_err_t ezservo_move_stop(uint8_t slave_id, uint32_t timeout_ms);

/**
 * @brief Dừng khẩn cấp, KHÔNG giảm tốc (Frame type 0x32, manual tr. 18)
 *
 * Tương đương FAS_EmergencyStop. Dừng đột ngột ngay lập tức, khác với
 * ezservo_move_stop() là có giảm tốc trước khi dừng.
 */
esp_err_t ezservo_emergency_stop(uint8_t slave_id, uint32_t timeout_ms);

/**
 * @brief Chạy về gốc (Frame type 0x33)
 *
 * Cách chạy theo parameter Org Method / Org Dir / Org Speed... trong driver.
 * Hàm trả về ngay khi driver nhận lệnh, không chờ về gốc xong.
 */
 esp_err_t ezservo_move_origin(uint8_t slave_id, uint32_t timeout_ms);

/**
 * @brief Chay toi cam bien Limit roi dung (Frame type 0x36)
 *
 * @param dir  0 = Limit-, 1 = Limit+
 */
 esp_err_t ezservo_move_to_limit(uint8_t slave_id, uint32_t speed_pps,
    uint8_t dir, uint32_t timeout_ms);

/**
 * @brief Chay Jog lien tuc theo toc do va chieu (Frame type 0x37, FAS_MoveVelocity)
 *
 * Motor chay mai o toc do speed_pps theo chieu dir cho den khi gap lenh dung
 * (0x31 / 0x32), cham Limit (neu driver bat Limit Stop) hoac Alarm.
 * Ham tra ve ngay khi driver nhan lenh.
 *
 * @param speed_pps  Toc do [pps], phai > 0
 * @param dir        EZSERVO_JOG_DIR_MINUS (0) hoac EZSERVO_JOG_DIR_PLUS (1)
 */
esp_err_t ezservo_move_velocity(uint8_t slave_id, uint32_t speed_pps,
    uint8_t dir, uint32_t timeout_ms);

/**
 * @brief Doi toc do chay khi motor DANG chay (Frame type 0x3A, FAS_VelocityOverride)
 *
 * Gui  : 4 byte toc do moi [pps]. Nhan: 1 byte Communication status.
 * Manual: toc do moi phai > 30 pps (EZSERVO_VELOCITY_OVERRIDE_MIN_PPS);
 * thoi gian tang / giam toc theo parameter 3 (Axis Acc Time) / 4 (Dec Time).
 * Chi co y nghia khi dang chay lenh vi tri (0x34 / 0x35).
 */
esp_err_t ezservo_velocity_override(uint8_t slave_id, uint32_t speed_pps,
    uint32_t timeout_ms);
#ifdef __cplusplus
}

#endif