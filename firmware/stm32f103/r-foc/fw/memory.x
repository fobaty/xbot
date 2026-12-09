/* STM32F103RCT6 on the hoverboard mainboard: 256 KiB flash, 48 KiB SRAM. */
MEMORY
{
    FLASH : ORIGIN = 0x08000000, LENGTH = 256K
    RAM   : ORIGIN = 0x20000000, LENGTH = 48K
}
