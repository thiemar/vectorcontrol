/*
Copyright (C) 2026 Thiemar Pty Ltd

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

/*
STM32F446 clocks and flash (stm32.h). The flash operations follow µBL's
(third_party/mubl/src/hal/stm32/flash.c): sectors erased 32 bits at a time
(VDD 2.7-3.6 V), half-word programming, and the ART data cache flushed
after each operation so that reads see the new contents.
*/

#include "stm32.h"

_Static_assert(BOARD_HSE_HZ == 8000000u, "the PLL settings are for an 8 MHz crystal");


/*
HSE (8 MHz) / 4 x 180 / 2: SYSCLK and HCLK at 180 MHz in over-drive, APB1
at 45 MHz, APB2 at 90 MHz; Q (unused) at 51 MHz. Five flash wait states
with prefetch and both caches. RM0390 5.1.4: the over-drive is switched on
with the PLL running and before the system clock moves to it.
*/
void clock_init(void) {
    putreg32(getreg32(STM32_RCC_CR) | RCC_CR_HSEON, STM32_RCC_CR);
    stm32_wait_or_reset(STM32_RCC_CR, RCC_CR_HSERDY, RCC_CR_HSERDY);

    putreg32(getreg32(STM32_RCC_APB1ENR) | RCC_APB1ENR_PWREN, STM32_RCC_APB1ENR);
    putreg32(getreg32(STM32_PWR_CR) | PWR_CR_VOS_SCALE1, STM32_PWR_CR);

    putreg32(RCC_CFGR_PPRE1_HCLKd4 | RCC_CFGR_PPRE2_HCLKd2, STM32_RCC_CFGR);
    putreg32(RCC_PLLCFGR_PLLM(4u) | RCC_PLLCFGR_PLLN(180u) | RCC_PLLCFGR_PLLP_2 |
             RCC_PLLCFGR_PLLSRC_HSE | RCC_PLLCFGR_PLLQ(7u) | RCC_PLLCFGR_PLLR(2u),
             STM32_RCC_PLLCFGR);
    putreg32(getreg32(STM32_RCC_CR) | RCC_CR_PLLON, STM32_RCC_CR);
    stm32_wait_or_reset(STM32_RCC_CR, RCC_CR_PLLRDY, RCC_CR_PLLRDY);

    putreg32(getreg32(STM32_PWR_CR) | PWR_CR_ODEN, STM32_PWR_CR);
    stm32_wait_or_reset(STM32_PWR_CSR, PWR_CSR_ODRDY, PWR_CSR_ODRDY);
    putreg32(getreg32(STM32_PWR_CR) | PWR_CR_ODSWEN, STM32_PWR_CR);
    stm32_wait_or_reset(STM32_PWR_CSR, PWR_CSR_ODSWRDY, PWR_CSR_ODSWRDY);

    putreg32(FLASH_ACR_LATENCY_5 | FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN,
             STM32_FLASH_ACR);
    putreg32(getreg32(STM32_RCC_CFGR) | RCC_CFGR_SW_PLL, STM32_RCC_CFGR);
    stm32_wait_or_reset(STM32_RCC_CFGR, RCC_CFGR_SWS_MASK, RCC_CFGR_SWS_PLL);

    putreg32(getreg32(STM32_RCC_AHB1ENR) | RCC_AHB1ENR_GPIO_ALL, STM32_RCC_AHB1ENR);
}


#define FLASH_KEY1 0x45670123u
#define FLASH_KEY2 0xcdef89abu
#define FLASH_SR_STATUS (FLASH_SR_EOP | FLASH_SR_ERRORS)

static void flash_unlock_(void) {
    if (getreg32(STM32_FLASH_CR) & FLASH_CR_LOCK) {
        putreg32(FLASH_KEY1, STM32_FLASH_KEYR);
        putreg32(FLASH_KEY2, STM32_FLASH_KEYR);
    }
    while (getreg32(STM32_FLASH_SR) & FLASH_SR_BSY);
    putreg32(FLASH_SR_STATUS, STM32_FLASH_SR);
}


static bool flash_wait_(void) {
    while (getreg32(STM32_FLASH_SR) & FLASH_SR_BSY);
    return (getreg32(STM32_FLASH_SR) & FLASH_SR_ERRORS) == 0u;
}


static bool flash_lock_(bool ok) {
    putreg32(FLASH_SR_STATUS, STM32_FLASH_SR);
    putreg32(FLASH_CR_LOCK, STM32_FLASH_CR);

    const uint32_t acr = getreg32(STM32_FLASH_ACR);
    putreg32(acr & ~FLASH_ACR_DCEN, STM32_FLASH_ACR);
    putreg32((acr & ~FLASH_ACR_DCEN) | FLASH_ACR_DCRST, STM32_FLASH_ACR);
    putreg32(acr, STM32_FLASH_ACR);
    return ok;
}


/* Sectors 0-3 are 16 KiB, 4 is 64 KiB, 5-7 are 128 KiB */
bool flash_erase(uint32_t addr) {
    const uint32_t offset = addr - STM32_FLASH_BASE;
    uint32_t sector;

    if (offset < 0x10000u && (offset & 0x3fffu) == 0u) {
        sector = offset >> 14;
    } else if (offset == 0x10000u) {
        sector = 4u;
    } else if (offset < STM32_FLASH_SIZE && offset >= 0x20000u && (offset & 0x1ffffu) == 0u) {
        sector = 4u + (offset >> 17);
    } else {
        return false;
    }
    flash_unlock_();
    putreg32(FLASH_CR_SER | (sector << FLASH_CR_SNB_SHIFT) | FLASH_CR_PSIZE_X32, STM32_FLASH_CR);
    putreg32(getreg32(STM32_FLASH_CR) | FLASH_CR_STRT, STM32_FLASH_CR);
    return flash_lock_(flash_wait_());
}


bool flash_write(uint32_t addr, const void* data, size_t size) {
    const uint8_t* p = (const uint8_t*)data;
    bool ok = addr >= STM32_FLASH_BASE && addr - STM32_FLASH_BASE < STM32_FLASH_SIZE &&
              (addr & 1u) == 0u;

    if (!ok) {
        return false;
    }
    flash_unlock_();
    putreg32(FLASH_CR_PG | FLASH_CR_PSIZE_X16, STM32_FLASH_CR);
    for (size_t i = 0u; ok && i < size; i += 2u) {
        const uint32_t high = i + 1u < size ? p[i + 1u] : 0xffu;
        putreg16((uint16_t)(p[i] | (high << 8)), addr + i);
        ok = flash_wait_();
    }
    return flash_lock_(ok);
}
