/*
Copyright (C) 2014-2026 Thiemar Pty Ltd

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in
all copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
*/

#include <cstdint>
#include <stm32.h>
#include "drv8305_spi.h"


/*
One 16-bit frame. The wait is bounded (about 20 us), so a stuck peripheral
gives a bad reading, which the caller reports, rather than a hang.
*/
static uint16_t drv8305_spi_frame_(uint16_t frame) {
    putreg32(getreg32(STM32_SPI3_CR1) | SPI_CR1_SPE, STM32_SPI3_CR1);
    stm32_gpiowrite(GPIO_DRV_CS, false);

    /* CS setup before the first clock edge (50 ns minimum) */
    for (volatile uint32_t x = 8u; x != 0u; x--);

    putreg32(frame, STM32_SPI3_DR);

    const uint32_t done = SPI_SR_TXE | SPI_SR_RXNE;
    const uint32_t mask = SPI_SR_TXE | SPI_SR_RXNE | SPI_SR_BSY;
    uint32_t n = 1000u;
    while (((getreg32(STM32_SPI3_SR) & mask) != done) && --n);

    const uint16_t result = n ? uint16_t(getreg32(STM32_SPI3_DR)) : 0xFFFFu;

    putreg32(getreg32(STM32_SPI3_CR1) & ~SPI_CR1_SPE, STM32_SPI3_CR1);
    stm32_gpiowrite(GPIO_DRV_CS, true);
    return result;
}


/*
DRV8305 SPI (SLVSCX2, section 7.5.1): clock idle low (CPOL = 0), data
latched on the falling edge (CPHA = 1), at most 10 MHz: PCLK1 / 4 = 9 MHz.
16-bit frames, RXNE at 16 bits.
*/
void drv8305_spi_init(void) {
    stm32_gpiowrite(GPIO_DRV_CS, true);
    putreg32(SPI_CR1_FPCLCKd4 | SPI_CR1_MSTR | SPI_CR1_CPHA | SPI_CR1_SSM |
             SPI_CR1_SSI, STM32_SPI3_CR1);
    putreg32(SPI_CR2_FRXTH | SPI_CR1_DS_16BIT, STM32_SPI3_CR2);
}


uint16_t drv8305_spi_read(uint8_t reg_addr) {
    return uint16_t(drv8305_spi_frame_(uint16_t(0x8000u |
                                                ((reg_addr & 0xFu) << 11u))) &
                    0x7FFu);
}


void drv8305_spi_write(uint8_t reg_addr, uint16_t reg_val) {
    (void)drv8305_spi_frame_(uint16_t(((reg_addr & 0xFu) << 11u) |
                                      (reg_val & 0x7FFu)));
}
