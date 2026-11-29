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
STM32F302 clocks and flash (stm32.h). The flash operations follow µBL's
(third_party/mubl/src/hal/stm32/flash.c): 2 KiB pages, half-word programming.
*/

#include "stm32.h"

_Static_assert(BOARD_HSE_HZ == 8000000u, "the PLL settings are for an 8 MHz crystal");


/*
HSE (8 MHz) x 9: SYSCLK, HCLK and APB2 at 72 MHz, APB1 at 36 MHz, two flash
wait states with the prefetch buffer
*/
void clock_init(void) {
    RCC->CR |= RCC_CR_HSEON;
    stm32_wait_or_reset(&RCC->CR, RCC_CR_HSERDY, RCC_CR_HSERDY);

    FLASH->ACR = (2u << FLASH_ACR_LATENCY_Pos) | FLASH_ACR_PRFTBE;
    RCC->CFGR2 = 0u;                            /* PREDIV / 1 */
    RCC->CFGR = RCC_CFGR_PLLSRC_HSE_PREDIV | RCC_CFGR_PLLMUL9 | RCC_CFGR_PPRE1_DIV2;
    RCC->CR |= RCC_CR_PLLON;
    stm32_wait_or_reset(&RCC->CR, RCC_CR_PLLRDY, RCC_CR_PLLRDY);

    RCC->CFGR |= RCC_CFGR_SW_PLL;
    stm32_wait_or_reset(&RCC->CFGR, RCC_CFGR_SWS, RCC_CFGR_SWS_PLL);

    RCC->AHBENR |= RCC_AHBENR_GPIOAEN | RCC_AHBENR_GPIOBEN | RCC_AHBENR_GPIOCEN |
                   RCC_AHBENR_GPIODEN | RCC_AHBENR_GPIOFEN;
}


#define FLASH_SR_STATUS (FLASH_SR_EOP | FLASH_SR_PGERR | FLASH_SR_WRPERR)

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
    return (FLASH->SR & (FLASH_SR_PGERR | FLASH_SR_WRPERR)) == 0u;
}


static bool flash_lock_(bool ok) {
    FLASH->SR = FLASH_SR_STATUS;
    FLASH->CR = FLASH_CR_LOCK;
    return ok;
}


bool flash_erase(uint32_t addr) {
    if (addr < FLASH_BASE || (addr & (STM32_FLASH_PAGE_SIZE - 1u)) != 0u) {
        return false;
    }
    flash_unlock_();
    FLASH->CR = FLASH_CR_PER;
    FLASH->AR = addr;
    FLASH->CR = FLASH_CR_PER | FLASH_CR_STRT;
    return flash_lock_(flash_wait_());
}


bool flash_write(uint32_t addr, const void* data, size_t size) {
    const uint8_t* p = (const uint8_t*)data;
    bool ok = addr >= FLASH_BASE && (addr & 1u) == 0u;

    if (!ok) {
        return false;
    }
    flash_unlock_();
    FLASH->CR = FLASH_CR_PG;
    for (size_t i = 0u; ok && i < size; i += 2u) {
        const uint32_t high = i + 1u < size ? p[i + 1u] : 0xffu;
        *(volatile uint16_t*)(uintptr_t)(addr + i) = (uint16_t)(p[i] | (high << 8));
        ok = flash_wait_();
    }
    return flash_lock_(ok);
}
