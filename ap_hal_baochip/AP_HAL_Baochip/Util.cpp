#include "Util.h"

#include <stddef.h>

extern "C" {
void *_sbrk(ptrdiff_t increment);
extern char __heap_end[];
}

uint32_t Baochip::Util::available_memory()
{
    return uint32_t(__heap_end - static_cast<char *>(_sbrk(0)));
}
