#include "ezservo_motion.h"
#include "ezservo_def.h"
#include "ezservo_transport.h"


/* =====================================================
 * HÀM NỘI BỘ
 * ===================================================== */

/*
 * Ghi số 32 bit vào data, byte thấp trước.
 * Cùng thứ tự với CRC của giao thức (Low byte, High byte).
 */
static void put_u32_le(uint8_t *buf, uint32_t value)
{
    buf[0] = (uint8_t)(value);
    buf[1] = (uint8_t)(value >> 8);
    buf[2] = (uint8_t)(value >> 16);
    buf[3] = (uint8_t)(value >> 24);
}

// Data chung của lệnh chạy: [vị trí 4 byte][tốc độ 4 byte]
static esp_err_t send_move(
    uint8_t slave_id,
    uint8_t frame_type,
    int32_t position,
    uint32_t speed_pps,
    uint32_t timeout_ms
)
{
    if (speed_pps == 0)
    {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t data[8];

    put_u32_le(&data[0], (uint32_t)position);
    put_u32_le(&data[4], speed_pps);

    return ezservo_send(slave_id, frame_type, data, sizeof(data),
                        NULL, 0, NULL, timeout_ms);
}


/* =====================================================
 * 0x35 - MoveSingleAxisIncPos (manual tr. 19)
 *
 * Gửi  : 8 byte [0..3] Incremental position [pulse], [4..7] Speed [pps]
 * Nhận : 1 byte Communication status
 * ===================================================== */

esp_err_t ezservo_move_inc_pos(
    uint8_t slave_id,
    int32_t inc_pos,
    uint32_t speed_pps,
    uint32_t timeout_ms
)
{
    return send_move(slave_id, EZSERVO_CMD_MOVE_INC_POS,
                     inc_pos, speed_pps, timeout_ms);
}


/* =====================================================
 * 0x34 - MoveSingleAxisAbsPos (manual tr. 19)
 *
 * Gửi  : 8 byte [0..3] Absolute position [pulse], [4..7] Speed [pps]
 * Nhận : 1 byte Communication status
 * ===================================================== */

esp_err_t ezservo_move_abs_pos(
    uint8_t slave_id,
    int32_t abs_pos,
    uint32_t speed_pps,
    uint32_t timeout_ms
)
{
    return send_move(slave_id, EZSERVO_CMD_MOVE_ABS_POS,
                     abs_pos, speed_pps, timeout_ms);
}


/* =====================================================
 * 0x80 - MoveSingleAxisAbsPosEx (Communication manual, bang Frame type)
 *
 * Gui  : 40 byte
 *          [0..3]   Absolute position [pulse]
 *          [4..7]   Speed [pps]
 *          [8..11]  Flag option: 0x0002 dung Custom Accel. Time,
 *                                0x0004 dung Custom Decel. Time
 *          [12..13] Custom Accel. Time [ms] (1~9999)
 *          [14..15] Custom Decel. Time [ms] (1~9999)
 *          [16..39] Reserved (0)
 * Nhan : 1 byte Communication status
 *
 * Luu y: thu tu byte cua 2 truong 2 byte theo cung quy uoc low byte truoc
 * nhu cac truong 4 byte khac; CHUA kiem chung tren driver that.
 * ===================================================== */

esp_err_t ezservo_move_abs_pos_ex(
    uint8_t slave_id,
    int32_t abs_pos,
    uint32_t speed_pps,
    uint16_t acc_ms,
    uint16_t dec_ms,
    uint32_t timeout_ms
)
{
    if (speed_pps == 0 ||
        acc_ms < EZSERVO_EX_TIME_MIN_MS || acc_ms > EZSERVO_EX_TIME_MAX_MS ||
        dec_ms < EZSERVO_EX_TIME_MIN_MS || dec_ms > EZSERVO_EX_TIME_MAX_MS)
    {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t data[40] = {0};

    put_u32_le(&data[0], (uint32_t)abs_pos);
    put_u32_le(&data[4], speed_pps);
    put_u32_le(&data[8], EZSERVO_EX_FLAG_CUSTOM_ACC | EZSERVO_EX_FLAG_CUSTOM_DEC);
    data[12] = (uint8_t)(acc_ms);
    data[13] = (uint8_t)(acc_ms >> 8);
    data[14] = (uint8_t)(dec_ms);
    data[15] = (uint8_t)(dec_ms >> 8);

    return ezservo_send(slave_id, EZSERVO_CMD_MOVE_ABS_POS_EX, data,
                        sizeof(data), NULL, 0, NULL, timeout_ms);
}


/* =====================================================
 * 0x31 - MoveStop (manual tr. 18)
 *
 * Gửi  : 0 byte
 * Nhận : 1 byte Communication status
 * ===================================================== */

esp_err_t ezservo_move_stop(uint8_t slave_id, uint32_t timeout_ms)
{
    return ezservo_send(slave_id, EZSERVO_CMD_MOVE_STOP,
                        NULL, 0, NULL, 0, NULL, timeout_ms);
}


/* =====================================================
 * 0x32 - EmergencyStop (manual tr. 18)
 *
 * Gửi  : 0 byte
 * Nhận : 1 byte Communication status
 * Dung ngay lap tuc, KHONG giam toc (khac 0x31 co giam toc).
 * ===================================================== */

esp_err_t ezservo_emergency_stop(uint8_t slave_id, uint32_t timeout_ms)
{
    return ezservo_send(slave_id, EZSERVO_CMD_EMERGENCY_STOP,
                        NULL, 0, NULL, 0, NULL, timeout_ms);
}


/* =====================================================
 * 0x56 - ClearPosition (manual tr. 25)
 *
 * Gửi  : 0 byte
 * Nhận : 1 byte Communication status
 * ===================================================== */

esp_err_t ezservo_clear_position(uint8_t slave_id, uint32_t timeout_ms)
{
    return ezservo_send(slave_id, EZSERVO_CMD_CLEAR_POSITION,
                        NULL, 0, NULL, 0, NULL, timeout_ms);
}

/* =====================================================
 * 0x33 - MoveOriginSingleAxis (manual tr. 19)
 *
 * Gửi  : 0 byte
 * Nhận : 1 byte Communication status
 * ===================================================== */

esp_err_t ezservo_move_origin(uint8_t slave_id, uint32_t timeout_ms)
 {
     return ezservo_send(slave_id, EZSERVO_CMD_MOVE_ORIGIN,
                         NULL, 0, NULL, 0, NULL, timeout_ms);
 }
 /* =====================================================
 * 0x36 - MoveToLimit (manual tr. 20)
 *
 * Gui  : 4 byte Speed [pps] + 1 byte Direction (0: -Limit, 1: +Limit)
 * Nhan : 1 byte Communication status
 * ===================================================== */

esp_err_t ezservo_move_to_limit(uint8_t slave_id, uint32_t speed_pps,
    uint8_t dir, uint32_t timeout_ms)
{
if (speed_pps == 0 || (dir != EZSERVO_LIMIT_DIR_MINUS &&
dir != EZSERVO_LIMIT_DIR_PLUS))
{
return ESP_ERR_INVALID_ARG;
}

uint8_t data[5];

put_u32_le(&data[0], speed_pps);
data[4] = dir;

return ezservo_send(slave_id, EZSERVO_CMD_MOVE_TO_LIMIT,
data, sizeof(data), NULL, 0, NULL, timeout_ms);
}

/* =====================================================
 * 0x37 - MoveVelocity / Jog (FAS_MoveVelocity, Communication Function manual)
 *
 * Gui  : 4 byte Speed [pps] + 1 byte Direction (0: -Jog, 1: +Jog)
 * Nhan : 1 byte Communication status
 * ===================================================== */

esp_err_t ezservo_move_velocity(uint8_t slave_id, uint32_t speed_pps,
    uint8_t dir, uint32_t timeout_ms)
{
    if (speed_pps == 0 || (dir != EZSERVO_JOG_DIR_MINUS &&
                           dir != EZSERVO_JOG_DIR_PLUS))
    {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t data[5];

    put_u32_le(&data[0], speed_pps);
    data[4] = dir;

    return ezservo_send(slave_id, EZSERVO_CMD_MOVE_VELOCITY,
                        data, sizeof(data), NULL, 0, NULL, timeout_ms);
}

/* =====================================================
 * 0x3A - VelocityOverride (FAS_VelocityOverride, Communication Function manual tr. 20)
 *
 * Gui  : 4 byte Changed running speed [pps] (phai > 30)
 * Nhan : 1 byte Communication status
 * ===================================================== */

esp_err_t ezservo_velocity_override(uint8_t slave_id, uint32_t speed_pps,
    uint32_t timeout_ms)
{
    if (speed_pps < EZSERVO_VELOCITY_OVERRIDE_MIN_PPS)
    {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t data[4];

    put_u32_le(&data[0], speed_pps);

    return ezservo_send(slave_id, EZSERVO_CMD_VELOCITY_OVERRIDE,
                        data, sizeof(data), NULL, 0, NULL, timeout_ms);
}
