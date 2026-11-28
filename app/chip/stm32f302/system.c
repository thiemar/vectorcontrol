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
    putreg32(getreg32(STM32_RCC_CR) | RCC_CR_HSEON, STM32_RCC_CR);
    stm32_wait_or_reset(STM32_RCC_CR, RCC_CR_HSERDY, RCC_CR_HSERDY);

    putreg32(FLASH_ACR_LATENCY_2 | FLASH_ACR_PRFTBE, STM32_FLASH_ACR);
    putreg32(0u, STM32_RCC_CFGR2);              /* PREDIV / 1 */
    putreg32(RCC_CFGR_PLLSRC_HSE_PREDIV | RCC_CFGR_PLLMUL_CLKx9 | RCC_CFGR_PPRE1_HCLKd2,
             STM32_RCC_CFGR);
    putreg32(getreg32(STM32_RCC_CR) | RCC_CR_PLLON, STM32_RCC_CR);
    stm32_wait_or_reset(STM32_RCC_CR, RCC_CR_PLLRDY, RCC_CR_PLLRDY);

    putreg32(getreg32(STM32_RCC_CFGR) | RCC_CFGR_SW_PLL, STM32_RCC_CFGR);
    stm32_wait_or_reset(STM32_RCC_CFGR, RCC_CFGR_SWS_MASK, RCC_CFGR_SWS_PLL);

    putreg32(getreg32(STM32_RCC_AHBENR) | RCC_AHBENR_IOP_ALL, STM32_RCC_AHBENR);
}


#define FLASH_KEY1 0x45670123u
#define FLASH_KEY2 0xcdef89abu
#define FLASH_SR_STATUS (FLASH_SR_EOP | FLASH_SR_PGERR | FLASH_SR_WRPRTERR)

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
    return (getreg32(STM32_FLASH_SR) & (FLASH_SR_PGERR | FLASH_SR_WRPRTERR)) == 0u;
}


static bool flash_lock_(bool ok) {
    putreg32(FLASH_SR_STATUS, STM32_FLASH_SR);
    putreg32(FLASH_CR_LOCK, STM32_FLASH_CR);
    return ok;
}


bool flash_erase(uint32_t addr) {
    if (addr < STM32_FLASH_BASE || (addr & (STM32_FLASH_PAGE_SIZE - 1u)) != 0u) {
        return false;
    }
    flash_unlock_();
    putreg32(FLASH_CR_PER, STM32_FLASH_CR);
    putreg32(addr, STM32_FLASH_AR);
    putreg32(FLASH_CR_PER | FLASH_CR_STRT, STM32_FLASH_CR);
    return flash_lock_(flash_wait_());
}


bool flash_write(uint32_t addr, const void* data, size_t size) {
    const uint8_t* p = (const uint8_t*)data;
    bool ok = addr >= STM32_FLASH_BASE && (addr & 1u) == 0u;

    if (!ok) {
        return false;
    }
    flash_unlock_();
    putreg32(FLASH_CR_PG, STM32_FLASH_CR);
    for (size_t i = 0u; ok && i < size; i += 2u) {
        const uint32_t high = i + 1u < size ? p[i + 1u] : 0xffu;
        putreg16((uint16_t)(p[i] | (high << 8)), addr + i);
        ok = flash_wait_();
    }
    return flash_lock_(ok);
}
