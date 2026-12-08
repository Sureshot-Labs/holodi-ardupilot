#include "Storage.h"

#include <string.h>

using namespace Baochip;

void Storage::read_block(void *dst, uint16_t src, size_t n)
{
    if (src + n > sizeof(_bytes)) {
        return;
    }
    memcpy(dst, &_bytes[src], n);
}

void Storage::write_block(uint16_t dst, const void *src, size_t n)
{
    if (dst + n > sizeof(_bytes)) {
        return;
    }
    memcpy(&_bytes[dst], src, n);
    _bytes_written += n;
}

bool Storage::get_storage_ptr(void *&ptr, size_t &size)
{
    ptr = _bytes;
    size = sizeof(_bytes);
    return true;
}
