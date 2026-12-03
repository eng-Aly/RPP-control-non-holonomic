#ifndef DFU_RESET_H
#define DFU_RESET_H

#include <stm32f4xx_hal.h>

class DFUReset {
public:
    static void JumpToSystemMemory();
    static void SoftReset();
};

#endif
