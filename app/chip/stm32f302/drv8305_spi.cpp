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

#include "drv8305_spi.h"

#include <cstdint>

#include "cmsis_device.h"

namespace {

mucore::stm32f3::Pin g_cs_pin{};

/*
One 16-bit frame. The wait is bounded (about 20 us), so a stuck peripheral
gives a bad reading, which the caller reports, rather than a hang.
*/
uint16_t drv8305_spi_frame_(uint16_t frame) {
  SPI3->CR1 |= SPI_CR1_SPE;
  mucore::stm32f3::gpio::write(g_cs_pin, false);

  /* CS setup before the first clock edge (50 ns minimum) */
  for (volatile uint32_t x = 8U; x != 0U; x--) {
  }

  *reinterpret_cast<volatile uint16_t*>(&SPI3->DR) = frame;

  const uint32_t done = SPI_SR_TXE | SPI_SR_RXNE;
  const uint32_t mask = SPI_SR_TXE | SPI_SR_RXNE | SPI_SR_BSY;
  uint32_t n = 1000U;
  while (((SPI3->SR & mask) != done) && --n) {
  }

  const uint16_t result =
      n ? *reinterpret_cast<const volatile uint16_t*>(&SPI3->DR) : 0xFFFFU;

  SPI3->CR1 &= ~SPI_CR1_SPE;
  mucore::stm32f3::gpio::write(g_cs_pin, true);
  return result;
}

}  // namespace

/*
DRV8305 SPI (SLVSCX2, section 7.5.1): clock idle low (CPOL = 0), data
latched on the falling edge (CPHA = 1), at most 10 MHz: PCLK1 / 4 = 9 MHz.
16-bit frames, RXNE at 16 bits.
*/
void drv8305_spi_init(mucore::stm32f3::Pin cs_pin) {
  g_cs_pin = cs_pin;
  mucore::stm32f3::gpio::write(g_cs_pin, true);
  // BR = 0b001 -> PCLK1 / 4 = 9 MHz.
  SPI3->CR1 = (1U << SPI_CR1_BR_Pos) | SPI_CR1_MSTR | SPI_CR1_CPHA |
              SPI_CR1_SSM | SPI_CR1_SSI;
  // DS = 15 (16-bit frame); FRXTH = 0 (16-bit RXNE threshold) or 1.
  SPI3->CR2 = SPI_CR2_FRXTH | (15U << SPI_CR2_DS_Pos);
}

uint16_t drv8305_spi_read(uint8_t reg_addr) {
  return static_cast<uint16_t>(drv8305_spi_frame_(static_cast<uint16_t>(
                                   0x8000U | ((reg_addr & 0xFU) << 11U))) &
                               0x7FFU);
}

void drv8305_spi_write(uint8_t reg_addr, uint16_t reg_val) {
  (void)drv8305_spi_frame_(
      static_cast<uint16_t>(((reg_addr & 0xFU) << 11U) | (reg_val & 0x7FFU)));
}
