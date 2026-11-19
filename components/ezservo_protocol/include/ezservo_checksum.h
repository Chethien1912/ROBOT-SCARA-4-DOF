#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * CRC-16 used by the protocol implementation in this project:
 * initial value 0xFFFF, reflected polynomial 0xA001.
 */
uint16_t ezservo_crc16(const uint8_t *data, size_t length);

#ifdef __cplusplus
}
#endif
// Nhiệm vụ của check sum//
/*CRC (Cyclic Redundancy Check) là một phương pháp phát hiện lỗi dữ liệu khi truyền thông
  ESP32 gửi lệnh đến driver Ezi-SERVO Plus-R qua RS485. 
  Trong quá trình truyền, dữ liệu có thể bị sai do nhiễu điện, dây truyền dẫn hoặc các vấn đề về tín hiệu.
  ESP32
  |
  | Dữ liệu + CRC
  v
 RS485
  |
  v> 
*/