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
    RCC->CR |= RCC_CR_HSEON;
    stm32_wait_or_reset(&RCC->CR, RCC_CR_HSERDY, RCC_CR_HSERDY);

    RCC->APB1ENR |= RCC_APB1ENR_PWREN;
    PWR->CR |= PWR_CR_VOS;                      /* scale 1 */

    RCC->CFGR = RCC_CFGR_PPRE1_DIV4 | RCC_CFGR_PPRE2_DIV2;
    RCC->PLLCFGR = (4u << RCC_PLLCFGR_PLLM_Pos) | (180u << RCC_PLLCFGR_PLLN_Pos) |
                   (0u << RCC_PLLCFGR_PLLP_Pos) /* P = 2 */ | RCC_PLLCFGR_PLLSRC_HSE |
                   (7u << RCC_PLLCFGR_PLLQ_Pos) | (2u << RCC_PLLCFGR_PLLR_Pos);
    RCC->CR |= RCC_CR_PLLON;
    stm32_wait_or_reset(&RCC->CR, RCC_CR_PLLRDY, RCC_CR_PLLRDY);

    PWR->CR |= PWR_CR_ODEN;
    stm32_wait_or_reset(&PWR->CSR, PWR_CSR_ODRDY, PWR_CSR_ODRDY);
    PWR->CR |= PWR_CR_ODSWEN;
    stm32_wait_or_reset(&PWR->CSR, PWR_CSR_ODSWRDY, PWR_CSR_ODSWRDY);

    FLASH->ACR = FLASH_ACR_LATENCY_5WS | FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN;
    RCC->CFGR |= RCC_CFGR_SW_PLL;
    stm32_wait_or_reset(&RCC->CFGR, RCC_CFGR_SWS, RCC_CFGR_SWS_PLL);

    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOCEN |
                    RCC_AHB1ENR_GPIODEN | RCC_AHB1ENR_GPIOEEN | RCC_AHB1ENR_GPIOFEN |
                    RCC_AHB1ENR_GPIOGEN | RCC_AHB1ENR_GPIOHEN;
}


#define FLASH_KEY1 0x45670123u
#define FLASH_KEY2 0xcdef89abu
#define FLASH_SR_ERRORS (FLASH_SR_PGSERR | FLASH_SR_PGPERR | FLASH_SR_PGAERR | FLASH_SR_WRPERR | \
                         FLASH_SR_SOP)
#define FLASH_SR_STATUS (FLASH_SR_EOP | FLASH_SR_ERRORS)

static void flash_unlock_(void) {
    if (FLASH->CR & FLASH_CR_LOCK) {
        FLASH->KEYR = FLASH_KEY1;
        FLASH->KEYR = FLASH_KEY2;
    }
    while (FLASH->SR & FLASH_SR_BSY);
    FLASH->SR = FLASH_SR_STATUS;
}


static bool flash_wait_(void) {
    while (FLASH->SR & FLASH_SR_BSY);
    return (FLASH->SR & FLASH_SR_ERRORS) == 0u;
}


static bool flash_lock_(bool ok) {
    FLASH->SR = FLASH_SR_STATUS;
    FLASH->CR = FLASH_CR_LOCK;

    const uint32_t acr = FLASH->ACR;
    FLASH->ACR = acr & ~FLASH_ACR_DCEN;
    FLASH->ACR = (acr & ~FLASH_ACR_DCEN) | FLASH_ACR_DCRST;
    FLASH->ACR = acr;
    return ok;
}


/* Sectors 0-3 are 16 KiB, 4 is 64 KiB, 5-7 are 128 KiB */
bool flash_erase(uint32_t addr) {
    const uint32_t offset = addr - FLASH_BASE;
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
    FLASH->CR = FLASH_CR_SER | (sector << FLASH_CR_SNB_Pos) | FLASH_CR_PSIZE_1;  /* x32 */
    FLASH->CR |= FLASH_CR_STRT;
    return flash_lock_(flash_wait_());
}


bool flash_write(uint32_t addr, const void* data, size_t size) {
    const uint8_t* p = (const uint8_t*)data;
    bool ok = addr >= FLASH_BASE && addr - FLASH_BASE < STM32_FLASH_SIZE &&
              (addr & 1u) == 0u;

    if (!ok) {
        return false;
    }
    flash_unlock_();
    FLASH->CR = FLASH_CR_PG | FLASH_CR_PSIZE_0;                 /* x16 */
    for (size_t i = 0u; ok && i < size; i += 2u) {
        const uint32_t high = i + 1u < size ? p[i + 1u] : 0xffu;
        *(volatile uint16_t*)(uintptr_t)(addr + i) = (uint16_t)(p[i] | (high << 8));
        ok = flash_wait_();
    }
    return flash_lock_(ok);
}
