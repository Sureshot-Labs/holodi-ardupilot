// Parameter storage in RAM: the layout and the AP_Param code paths are the
// real ones, but nothing survives a reset. A real port writes it to RRAM.
#pragma once

#include <AP_HAL/AP_HAL.h>

#include "AP_HAL_Baochip_Namespace.h"

class Baochip::Storage : public AP_HAL::Storage {
public:
    void init() override {}
    void read_block(void *dst, uint16_t src, size_t n) override;
    void write_block(uint16_t dst, const void *src, size_t n) override;
    bool get_storage_ptr(void *&ptr, size_t &size) override;

    // Bytes written since start, for the bench report.
    uint32_t bytes_written() const { return _bytes_written; }

private:
    uint8_t _bytes[HAL_STORAGE_SIZE];
    uint32_t _bytes_written;
};
