#include "ezservo_frame.h"
#include "ezservo_def.h"
#include "ezservo_checksum.h"

#include <stdbool.h>
#include <string.h>


/* =====================================================
 * 1. HÀM NỘI BỘ
 * ===================================================== */

// Ghi 1 byte vào bộ đệm, kiểm tra tràn
static esp_err_t frame_put_byte(
    uint8_t *out,
    size_t out_size,
    size_t *pos,
    uint8_t value
)
{
    if (*pos >= out_size)
    {
        return ESP_ERR_INVALID_SIZE;
    }

    out[(*pos)++] = value;

    return ESP_OK;
}

/*
 * Byte stuffing (manual tr. 8):
 * Gặp 0xAA trong frame data thì chèn thêm 1 byte 0xAA ngay sau.
 */
static esp_err_t frame_put_stuffed(
    uint8_t *out,
    size_t out_size,
    size_t *pos,
    uint8_t value
)
{
    esp_err_t err = frame_put_byte(out, out_size, pos, value);

    if (err != ESP_OK || value != EZSERVO_STUFF_BYTE)
    {
        return err;
    }

    return frame_put_byte(out, out_size, pos, EZSERVO_STUFF_BYTE);
}


/* =====================================================
 * 2. GOM KHUNG
 * ===================================================== */

esp_err_t ezservo_frame_pack(
    const ezservo_frame_t *frame,
    uint8_t *out,
    size_t out_size,
    size_t *out_len
)
{
    if (frame == NULL || out == NULL || out_len == NULL ||
        frame->data_len > EZSERVO_FRAME_MAX_DATA_LEN)
    {
        return ESP_ERR_INVALID_ARG;
    }

    *out_len = 0;

    /*
     * Bước 1: Frame data thô [Slave ID][Frame type][Data...]
     */
    uint8_t raw[EZSERVO_FRAME_RAW_MAX_LEN];
    size_t raw_len = 0;

    raw[raw_len++] = frame->slave_id;
    raw[raw_len++] = frame->frame_type;

    memcpy(&raw[raw_len], frame->data, frame->data_len);
    raw_len += frame->data_len;

    /*
     * Bước 2: CRC tính trên Slave ID + Frame type + Data
     * Gửi Low byte trước, High byte sau (manual tr. 8)
     */
    uint16_t crc = ezservo_crc16(raw, raw_len);

    raw[raw_len++] = (uint8_t)(crc & 0xFF);
    raw[raw_len++] = (uint8_t)(crc >> 8);

    /*
     * Bước 3: Header + Frame data (stuffing) + Tail
     */
    size_t pos = 0;
    esp_err_t err;

    err = frame_put_byte(out, out_size, &pos, EZSERVO_HEADER_1);
    if (err != ESP_OK) return err;

    err = frame_put_byte(out, out_size, &pos, EZSERVO_HEADER_2);
    if (err != ESP_OK) return err;

    for (size_t i = 0; i < raw_len; i++)
    {
        err = frame_put_stuffed(out, out_size, &pos, raw[i]);
        if (err != ESP_OK) return err;
    }

    err = frame_put_byte(out, out_size, &pos, EZSERVO_TAIL_1);
    if (err != ESP_OK) return err;

    err = frame_put_byte(out, out_size, &pos, EZSERVO_TAIL_2);
    if (err != ESP_OK) return err;

    *out_len = pos;

    return ESP_OK;
}


/* =====================================================
 * 3. TÁCH KHUNG
 * ===================================================== */

esp_err_t ezservo_frame_unpack(
    const uint8_t *in,
    size_t in_len,
    ezservo_frame_t *frame
)
{
    if (in == NULL || frame == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    /*
     * Bước 1: Tìm Header AA CC
     */
    size_t i = 0;

    while (i + 1 < in_len &&
           !(in[i] == EZSERVO_HEADER_1 && in[i + 1] == EZSERVO_HEADER_2))
    {
        i++;
    }

    if (i + 1 >= in_len)
    {
        return ESP_ERR_NOT_FOUND;
    }

    i += 2;

    /*
     * Bước 2: Đọc tới Tail AA EE, bỏ byte stuffing
     */
    uint8_t raw[EZSERVO_FRAME_RAW_MAX_LEN];
    size_t raw_len = 0;
    bool tail_found = false;

    while (i < in_len)
    {
        uint8_t value = in[i];

        if (value == EZSERVO_STUFF_BYTE)
        {
            if (i + 1 >= in_len)
            {
                break;
            }

            if (in[i + 1] == EZSERVO_TAIL_2)
            {
                tail_found = true;
                break;
            }

            // Sau 0xAA chỉ được là AA, CC hoặc EE (manual tr. 8)
            if (in[i + 1] != EZSERVO_STUFF_BYTE)
            {
                return ESP_ERR_INVALID_RESPONSE;
            }

            // AA AA -> 1 byte AA
            i++;
        }

        if (raw_len >= sizeof(raw))
        {
            return ESP_ERR_INVALID_SIZE;
        }

        raw[raw_len++] = value;
        i++;
    }

    if (!tail_found)
    {
        return ESP_ERR_INVALID_SIZE;
    }

    // Tối thiểu: Slave ID + Frame type + CRC(2)
    if (raw_len < 4)
    {
        return ESP_ERR_INVALID_RESPONSE;
    }

    /*
     * Bước 3: Kiểm tra CRC
     */
    size_t payload_len = raw_len - 2;

    uint16_t crc_rx = (uint16_t)raw[payload_len] |
                      ((uint16_t)raw[payload_len + 1] << 8);

    if (ezservo_crc16(raw, payload_len) != crc_rx)
    {
        return ESP_ERR_INVALID_CRC;
    }

    /*
     * Bước 4: Đưa vào cấu trúc frame
     */
    frame->slave_id   = raw[0];
    frame->frame_type = raw[1];
    frame->data_len   = payload_len - 2;

    memcpy(frame->data, &raw[2], frame->data_len);

    return ESP_OK;
}