#pragma once
#include <cstdint>

namespace usb_cdc_fs {

void init();
bool is_configured();
bool read_byte(uint8_t* out_byte);
void write_bytes(const uint8_t* data, uint32_t len);

} // namespace usb_cdc_fs
