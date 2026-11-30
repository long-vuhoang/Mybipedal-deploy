#pragma once
#include <cstdint>

// CRC-16 (CCITT), table-based. ptr includes the 0x55 0xAA header.
uint16_t Get_CRC16(const uint8_t* ptr, uint16_t len);
