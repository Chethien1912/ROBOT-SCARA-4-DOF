#include "ezservo_checksum.h"

uint16_t ezservo_crc16(const uint8_t *data, size_t length)
{
    uint16_t crc = 0xFFFF;

    if (data == NULL) {
        return crc;
    }

    for (size_t i = 0; i < length; i++) {
        crc ^= data[i];

        for (uint8_t bit = 0; bit < 8; bit++) {
            if (crc & 0x0001) {
                crc = (crc >> 1) ^ 0xA001;
            } else {
                crc >>= 1;
            }
        }
    }

    return crc; // kết quả trả về dữ liệu 2 byte 
}
