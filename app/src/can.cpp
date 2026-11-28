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
#include <irq.h>
#include "can.h"


#define INAK_TIMEOUT          65535
#define SJW_POS               24
#define BS1_POS               16
#define BS2_POS               20

#define QUANTA 9

#define CAN_1MBAUD_SJW 0
#define CAN_1MBAUD_BS1 6u
#define CAN_1MBAUD_BS2 0
#define CAN_1MBAUD_PRESCALER (STM32_PCLK1_FREQUENCY/1000000/QUANTA)

#define CAN_500KBAUD_SJW 0
#define CAN_500KBAUD_BS1 6u
#define CAN_500KBAUD_BS2 0
#define CAN_500KBAUD_PRESCALER (STM32_PCLK1_FREQUENCY/500000/QUANTA)

#define CAN_250KBAUD_SJW 0
#define CAN_250KBAUD_BS1 6u
#define CAN_250KBAUD_BS2 0
#define CAN_250KBAUD_PRESCALER (STM32_PCLK1_FREQUENCY/250000/QUANTA)

#define CAN_125KBAUD_SJW 0
#define CAN_125KBAUD_BS1 6u
#define CAN_125KBAUD_BS2 0
#define CAN_125KBAUD_PRESCALER (STM32_PCLK1_FREQUENCY/125000/QUANTA)

#define CAN_BTR_LBK_SHIFT 30
#define CAN_TSR_RQCP_SHFTS    8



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

    putreg32(CAN_MCR_DBF | CAN_MCR_INRQ, STM32_CAN1_MCR);

    /* Wait until initialization mode is acknowledged */

    for (timeout = INAK_TIMEOUT; timeout > 0; timeout--) {
        if ((getreg32(STM32_CAN1_MSR) & CAN_MSR_INAK) != 0) {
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


    putreg32(bitrates[speedndx] | CAN_Mode_Normal << CAN_BTR_LBK_SHIFT, STM32_CAN1_BTR);
    putreg32(CAN_MCR_ABOM | CAN_MCR_AWUM | CAN_MCR_DBF | CAN_MCR_TXFP, STM32_CAN1_MCR);

    for (timeout = INAK_TIMEOUT; timeout > 0; timeout--) {
        if ((getreg32(STM32_CAN1_MSR) & CAN_MSR_INAK) == 0) {
            /* We are in initialization mode */
            break;
        }
    }

    if (timeout < 1) {
        return -1;
    }

    /* Received frames by interrupt, below the control interrupt's priority */
    rx_head_ = rx_tail_ = rx_dropped_ = 0u;
    putreg32(CAN_IER_FMPIE0 | CAN_IER_FMPIE1, STM32_CAN1_IER);
    up_prioritize_irq(STM32_IRQ_CAN1RX0, NVIC_SYSH_PRIORITY_DEFAULT);
    up_prioritize_irq(STM32_IRQ_CAN1RX1, NVIC_SYSH_PRIORITY_DEFAULT);
    up_enable_irq(STM32_IRQ_CAN1RX0);
    up_enable_irq(STM32_IRQ_CAN1RX1);
    return 0;
}


bool can_is_ready(uint8_t mailbox) {
    return getreg32(STM32_CAN1_TSR) & (CAN_TSR_TME0 << mailbox);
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
    while ((getreg32(STM32_CAN1_TSR) & mask) == 0);

    /*
     * To allow detection of completion  - Set the LEC to
     * 'No error' state off all 1s
     */

    putreg32(CAN_ESR_LEC_MASK, STM32_CAN1_ESR);

    putreg32(length & CAN_TDTR_DLC_MASK, STM32_CAN1_TDTR(mailbox));
    putreg32(data[0], STM32_CAN1_TDLR(mailbox));
    putreg32(data[1], STM32_CAN1_TDHR(mailbox));
    putreg32((message_id << CAN_TIR_EXID_SHIFT) | CAN_TIR_IDE | CAN_TIR_TXRQ,
         STM32_CAN1_TIR(mailbox));
}


static void can_drain_fifo_(uint32_t fifo) {
    const uint32_t rfr = fifo ? STM32_CAN1_RF1R : STM32_CAN1_RF0R;

    while (getreg32(rfr) & CAN_RFR_FMP_MASK) {
        const uint32_t head = rx_head_;
        if (head - rx_tail_ < CAN_RX_QUEUE_LENGTH) {
            struct can_rx_frame_t& f = rx_queue_[head % CAN_RX_QUEUE_LENGTH];
            f.id = (getreg32(STM32_CAN1_RIR(fifo)) & CAN_RIR_EXID_MASK) >>
                   CAN_RIR_EXID_SHIFT;
            f.dlc = (getreg32(STM32_CAN1_RDTR(fifo)) & CAN_RDTR_DLC_MASK) >>
                    CAN_RDTR_DLC_SHIFT;
            f.data[0] = getreg32(STM32_CAN1_RDLR(fifo));
            f.data[1] = getreg32(STM32_CAN1_RDHR(fifo));
            asm volatile ("" ::: "memory");
            rx_head_ = head + 1u;
        } else {
            rx_dropped_ = rx_dropped_ + 1u;
        }
        /* Release the FIFO entry */
        putreg32(CAN_RFR_RFOM, rfr);
    }
    /* A frame lost in hardware, before the interrupt ran */
    if (getreg32(rfr) & CAN_RFR_FOVR) {
        putreg32(CAN_RFR_FOVR, rfr);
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
    const uint32_t tsr = getreg32(STM32_CAN1_TSR);
    for (int mailbox = 0; mailbox < 3; mailbox++) {
        if (tsr & (CAN_TSR_TME0 << mailbox)) {
            return mailbox;
        }
    }
    return -1;
}


bool can_tx_idle(void) {
    const uint32_t empty = CAN_TSR_TME0 | CAN_TSR_TME1 | CAN_TSR_TME2;
    return (getreg32(STM32_CAN1_TSR) & empty) == empty;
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
    putreg32(getreg32(STM32_CAN1_FMR) | CAN_FMR_FINIT, STM32_CAN1_FMR);
    /* Disable this filter while it changes */
    putreg32(getreg32(STM32_CAN1_FA1R) & ~bit, STM32_CAN1_FA1R);
    /* One 32-bit filter in identifier-and-mask mode, extended frames */
    putreg32(getreg32(STM32_CAN1_FS1R) | bit, STM32_CAN1_FS1R);
    putreg32(getreg32(STM32_CAN1_FM1R) & ~bit, STM32_CAN1_FM1R);
    putreg32(((id & 0x1FFFFFFFu) << CAN_RIR_EXID_SHIFT) | CAN_RIR_IDE,
             STM32_CAN1_FIR(bank, 1));
    putreg32(((mask & 0x1FFFFFFFu) << CAN_RIR_EXID_SHIFT) | CAN_RIR_IDE,
             STM32_CAN1_FIR(bank, 2));

    if (fifo) {
        putreg32(getreg32(STM32_CAN1_FFA1R) | bit, STM32_CAN1_FFA1R);
    } else {
        putreg32(getreg32(STM32_CAN1_FFA1R) & ~bit, STM32_CAN1_FFA1R);
    }

    putreg32(getreg32(STM32_CAN1_FA1R) | bit, STM32_CAN1_FA1R);
    putreg32(getreg32(STM32_CAN1_FMR) & ~CAN_FMR_FINIT, STM32_CAN1_FMR);
}


void can_clear_filter(uint8_t bank) {
    putreg32(getreg32(STM32_CAN1_FMR) | CAN_FMR_FINIT, STM32_CAN1_FMR);
    putreg32(getreg32(STM32_CAN1_FA1R) & ~(1u << bank), STM32_CAN1_FA1R);
    putreg32(getreg32(STM32_CAN1_FMR) & ~CAN_FMR_FINIT, STM32_CAN1_FMR);
}
