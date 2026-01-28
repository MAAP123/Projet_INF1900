#include "debug.h"

extern "C"
{
    uint32_t __debug_baud __attribute__((weak)) = 2400;
}

#ifdef DEBUG
__attribute__((constructor)) static void __debug_autoinit()
{
    uart::init(__debug_baud);
    uart::puts("[DEBUG] UART ready\r\n");
}
#else
// do nothing
#endif