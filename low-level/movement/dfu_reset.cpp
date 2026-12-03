#include <dfu_reset.h>

void DFUReset::JumpToSystemMemory() {
    void (*SysMemBootJump)(void);

    // Enable the SYSCFG peripheral
    __HAL_RCC_SYSCFG_CLK_ENABLE();

    // Set system memory address where bootloader lives (for STM32F401: 0x1FFF0000)
    uint32_t sysMemAddr = 0x1FFF0000;

    // Disable USB or any other peripheral that might interfere
    HAL_RCC_DeInit();
    HAL_DeInit();

    // Remap system memory to 0x00000000 (optional on some MCUs)
    SYSCFG->MEMRMP = 0x01;

    // Set main stack pointer
    __set_MSP(*((uint32_t *)sysMemAddr));

    // Set jump address
    SysMemBootJump = (void (*)(void)) (*((uint32_t *)(sysMemAddr + 4)));

    // Jump to bootloader
    SysMemBootJump();
}

void DFUReset::SoftReset() {
  NVIC_SystemReset();
}