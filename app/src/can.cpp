/****************************************************************************
 *
 *   Copyright (c) 2015 PX4 Development Team. All rights reserved.
 *       Author: Ben Dyer <ben_dyer@mac.com>
 *               Pavel Kirienko <pavel.kirienko@zubax.com>
 *               David Sidrane <david_s5@nscdg.com>
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

#include <cstring>
#include <stm32.h>
#include "can.h"


#define INAK_TIMEOUT          65535
#define SJW_POS               24
#define BS1_POS               16
#define BS2_POS               20

#define QUANTA 9

#define CAN_1MBAUD_SJW 0
#define CAN_1MBAUD_BS1 6u
#define CAN_1MBAUD_BS2 0
#define CAN_1MBAUD_PRESCALER (STM32_PCLK1_HZ/1000000/QUANTA)

#define CAN_500KBAUD_SJW 0
#define CAN_500KBAUD_BS1 6u
#define CAN_500KBAUD_BS2 0
#define CAN_500KBAUD_PRESCALER (STM32_PCLK1_HZ/500000/QUANTA)

#define CAN_250KBAUD_SJW 0
#define CAN_250KBAUD_BS1 6u
#define CAN_250KBAUD_BS2 0
#define CAN_250KBAUD_PRESCALER (STM32_PCLK1_HZ/250000/QUANTA)

#define CAN_125KBAUD_SJW 0
#define CAN_125KBAUD_BS1 6u
#define CAN_125KBAUD_BS2 0
#define CAN_125KBAUD_PRESCALER (STM32_PCLK1_HZ/125000/QUANTA)

#define CAN_TSR_RQCP_SHFTS    8

/* Debug freeze (MCR bit 16), which the F302's device header leaves out */
#ifndef CAN_MCR_DBF
#define CAN_MCR_DBF (1u << 16)
#endif

/* The 29-bit identifier in a mailbox or filter: STID and EXID together */
static constexpr uint32_t kExtendedId = CAN_TI0R_STID | CAN_TI0R_EXID;



/*
Receive queue: written by the two FIFO interrupts (same priority, so they do
not pre-empt each other), read by the main loop. One producer side and one
consumer, so the indices need only compiler barriers on a single core.
*/
struct can_rx_frame_t {
    uint32_t id;
    uint32_t dlc;
    uint32_t data[2];
};

static struct can_rx_frame_t rx_queue_[CAN_RX_QUEUE_LENGTH];
static volatile uint32_t rx_head_;     /* next to write (interrupts) */
static volatile uint32_t rx_tail_;     /* next to read (main loop) */
static volatile uint32_t rx_dropped_;


static can_speed_t can_freq2speed_(int freq)
{
    return freq == 1000000u ? CAN_1MBAUD :
           freq ==  500000u ? CAN_500KBAUD :
           freq ==  250000u ? CAN_250KBAUD :
                              CAN_125KBAUD;
}


int can_init(int freq)
{
    int speedndx = can_freq2speed_(freq) - 1u;

    const uint32_t bitrates[] = {
        (CAN_125KBAUD_SJW << SJW_POS) |
        (CAN_125KBAUD_BS1 << BS1_POS) |
        (CAN_125KBAUD_BS2 << BS2_POS) | (CAN_125KBAUD_PRESCALER - 1),

        (CAN_250KBAUD_SJW << SJW_POS) |
        (CAN_250KBAUD_BS1 << BS1_POS) |
        (CAN_250KBAUD_BS2 << BS2_POS) | (CAN_250KBAUD_PRESCALER - 1),

        (CAN_500KBAUD_SJW << SJW_POS) |
        (CAN_500KBAUD_BS1 << BS1_POS) |
        (CAN_500KBAUD_BS2 << BS2_POS) | (CAN_500KBAUD_PRESCALER - 1),

        (CAN_1MBAUD_SJW   << SJW_POS) |
        (CAN_1MBAUD_BS1   << BS1_POS) |
        (CAN_1MBAUD_BS2   << BS2_POS) | (CAN_1MBAUD_PRESCALER - 1)
    };

    uint32_t timeout;
    /*
     *  Reset state is 0x0001 0002 CAN_MCR_DBF|CAN_MCR_SLEEP
     *  knock down Sleep and raise CAN_MCR_INRQ
     */

    STM32_CAN->MCR = CAN_MCR_DBF | CAN_MCR_INRQ;

    /* Wait until initialization mode is acknowledged */

    for (timeout = INAK_TIMEOUT; timeout > 0; timeout--) {
        if ((STM32_CAN->MSR & CAN_MSR_INAK) != 0) {
            /* We are in initialization mode */
            break;
        }
    }

    if (timeout < 1) {
        /*
         * Initialization failed, not much we can do now other than try a normal
         * startup. */
        return -1;
    }


    STM32_CAN->BTR = bitrates[speedndx] | CAN_Mode_Normal << CAN_BTR_LBKM_Pos;
    STM32_CAN->MCR = CAN_MCR_ABOM | CAN_MCR_AWUM | CAN_MCR_DBF | CAN_MCR_TXFP;

    for (timeout = INAK_TIMEOUT; timeout > 0; timeout--) {
        if ((STM32_CAN->MSR & CAN_MSR_INAK) == 0) {
            /* We are in initialization mode */
            break;
        }
    }

    if (timeout < 1) {
        return -1;
    }

    /* Received frames by interrupt, below the control interrupt's priority */
    rx_head_ = rx_tail_ = rx_dropped_ = 0u;
    STM32_CAN->IER = CAN_IER_FMPIE0 | CAN_IER_FMPIE1;
    NVIC_SetPriority(STM32_IRQ_CAN_RX0, NVIC_PRIORITY_DEFAULT);
    NVIC_SetPriority(STM32_IRQ_CAN_RX1, NVIC_PRIORITY_DEFAULT);
    NVIC_EnableIRQ(STM32_IRQ_CAN_RX0);
    NVIC_EnableIRQ(STM32_IRQ_CAN_RX1);
    return 0;
}


bool can_is_ready(uint8_t mailbox) {
    return STM32_CAN->TSR & (CAN_TSR_TME0 << mailbox);
}


void can_tx(
    uint8_t mailbox,
    uint32_t message_id,
    size_t length,
    const uint8_t *message
) {
    uint32_t data[2];

    memcpy(data, message, sizeof(data));

    uint32_t mask = CAN_TSR_TME0 << mailbox;
    while ((STM32_CAN->TSR & mask) == 0);

    /*
     * To allow detection of completion  - Set the LEC to
     * 'No error' state off all 1s
     */

    STM32_CAN->ESR = CAN_ESR_LEC;

    STM32_CAN->sTxMailBox[mailbox].TDTR = length & CAN_TDT0R_DLC;
    STM32_CAN->sTxMailBox[mailbox].TDLR = data[0];
    STM32_CAN->sTxMailBox[mailbox].TDHR = data[1];
    STM32_CAN->sTxMailBox[mailbox].TIR = (message_id << CAN_TI0R_EXID_Pos) | CAN_TI0R_IDE |
                                         CAN_TI0R_TXRQ;
}


static void can_drain_fifo_(uint32_t fifo) {
    /* RF1R has RF0R's layout */
    volatile uint32_t* const rfr = fifo ? &STM32_CAN->RF1R : &STM32_CAN->RF0R;

    while (*rfr & CAN_RF0R_FMP0) {
        const uint32_t head = rx_head_;
        if (head - rx_tail_ < CAN_RX_QUEUE_LENGTH) {
            struct can_rx_frame_t& f = rx_queue_[head % CAN_RX_QUEUE_LENGTH];
            f.id = (STM32_CAN->sFIFOMailBox[fifo].RIR & kExtendedId) >> CAN_RI0R_EXID_Pos;
            f.dlc = (STM32_CAN->sFIFOMailBox[fifo].RDTR & CAN_RDT0R_DLC) >> CAN_RDT0R_DLC_Pos;
            f.data[0] = STM32_CAN->sFIFOMailBox[fifo].RDLR;
            f.data[1] = STM32_CAN->sFIFOMailBox[fifo].RDHR;
            asm volatile ("" ::: "memory");
            rx_head_ = head + 1u;
        } else {
            rx_dropped_ = rx_dropped_ + 1u;
        }
        /* Release the FIFO entry */
        *rfr = CAN_RF0R_RFOM0;
    }
    /* A frame lost in hardware, before the interrupt ran */
    if (*rfr & CAN_RF0R_FOVR0) {
        *rfr = CAN_RF0R_FOVR0;
        rx_dropped_ = rx_dropped_ + 1u;
    }
}


extern "C" void stm32_can1rx0(void) {
    can_drain_fifo_(0u);
}


extern "C" void stm32_can1rx1(void) {
    can_drain_fifo_(1u);
}


bool can_rx(
    uint32_t *message_id,
    size_t *length,
    uint8_t *message
) {
    const uint32_t tail = rx_tail_;
    if (tail == rx_head_) {
        return false;
    }
    asm volatile ("" ::: "memory");
    const struct can_rx_frame_t& f = rx_queue_[tail % CAN_RX_QUEUE_LENGTH];
    *message_id = f.id;
    *length = f.dlc > 8u ? 8u : f.dlc;
    memcpy(message, f.data, sizeof(f.data));
    asm volatile ("" ::: "memory");
    rx_tail_ = tail + 1u;
    return true;
}


uint32_t can_rx_dropped(void) {
    return rx_dropped_;
}


int can_free_mailbox(void) {
    const uint32_t tsr = STM32_CAN->TSR;
    for (int mailbox = 0; mailbox < 3; mailbox++) {
        if (tsr & (CAN_TSR_TME0 << mailbox)) {
            return mailbox;
        }
    }
    return -1;
}


bool can_tx_idle(void) {
    const uint32_t empty = CAN_TSR_TME0 | CAN_TSR_TME1 | CAN_TSR_TME2;
    return (STM32_CAN->TSR & empty) == empty;
}


void can_set_filter(
    uint8_t fifo,
    uint8_t bank,
    uint32_t id,
    uint32_t mask
) {
    const uint32_t bit = 1u << bank;

    /*
    Filter initialisation mode. Read-modify-write: on the F446 the same
    register holds CAN2SB, the first bank of CAN2, which must stay where it
    is (writing zero would give every bank to CAN2).
    */
    STM32_CAN->FMR |= CAN_FMR_FINIT;
    /* Disable this filter while it changes */
    STM32_CAN->FA1R &= ~bit;
    /* One 32-bit filter in identifier-and-mask mode, extended frames */
    STM32_CAN->FS1R |= bit;
    STM32_CAN->FM1R &= ~bit;
    STM32_CAN->sFilterRegister[bank].FR1 = ((id & 0x1FFFFFFFu) << CAN_RI0R_EXID_Pos) | CAN_RI0R_IDE;
    STM32_CAN->sFilterRegister[bank].FR2 = ((mask & 0x1FFFFFFFu) << CAN_RI0R_EXID_Pos) | CAN_RI0R_IDE;

    if (fifo) {
        STM32_CAN->FFA1R |= bit;
    } else {
        STM32_CAN->FFA1R &= ~bit;
    }

    STM32_CAN->FA1R |= bit;
    STM32_CAN->FMR &= ~CAN_FMR_FINIT;
}

