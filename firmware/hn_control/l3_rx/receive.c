// SPDX-License-Identifier: Apache-2.0
// STM32G474RE L3 register-level RX demonstrator. No command or TX path.
// Counts valid packets only. These observations cannot authorize motion.
#include "stm32g4xx_hal.h"
#include "l3_pins.h"
#include "go_m8010.h"

_Static_assert(HN_PIN_BOARD == HN_L3 && HN_PIN_CONFIG == HN_CONFIG_L3 &&
               HN_PIN_RX_ONLY && !HN_PIN_REAL_ALLOWED, "L3 observer only");
_Static_assert(HN_PIN_REVISION == 0x940e998bu, "review UART alternate functions for this revision");
static const uint8_t rx[] = HN_PIN_RX, de[] = HN_PIN_DE;
static const uint8_t af[] = {5, 7, 7, 5};
static USART_TypeDef *const uart[] = {UART4, USART1, USART3, UART5};
static DMA_Channel_TypeDef *const dma[] = {DMA1_Channel1, DMA1_Channel2, DMA1_Channel3, DMA1_Channel4};
static DMAMUX_Channel_TypeDef *const mux[] = {DMAMUX1_Channel0, DMAMUX1_Channel1,
                                             DMAMUX1_Channel2, DMAMUX1_Channel3};
static const uint8_t request[] = {DMA_REQUEST_UART4_RX, DMA_REQUEST_USART1_RX,
                                  DMA_REQUEST_USART3_RX, DMA_REQUEST_UART5_RX};
static FDCAN_HandleTypeDef can;
enum { RING = 128, CLOCK_FAULT = 1, UART_FAULT, CAN_FAULT, DMA_LOSS, CAN_LOSS };
static volatile uint8_t ring[HN_LEGS][RING];
static unsigned tail[HN_LEGS];
static volatile struct {
    uint32_t fault, count[HN_LEGS], slots, rejected, can_count, can_seq, input;
} observation;

static GPIO_TypeDef *port(unsigned pin)
{
    return (GPIO_TypeDef *)(GPIOA_BASE + 0x400u * (pin / 16u));
}

static void pin_mode(unsigned pin, unsigned mode, unsigned function)
{
    GPIO_TypeDef *gpio = port(pin);
    unsigned bit = pin % 16, shift = 4 * (bit % 8);
    if (mode == 2)
        MODIFY_REG(gpio->AFR[bit/8], 15u << shift, function << shift);
    MODIFY_REG(gpio->MODER, 3u << (2*bit), mode << (2*bit));
}

static void isolate(void)
{
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN | RCC_AHB2ENR_GPIOBEN |
                     RCC_AHB2ENR_GPIOCEN | RCC_AHB2ENR_GPIODEN;
    (void)RCC->AHB2ENR;
    // Preload all five latches LOW before changing even one output mode.
    port(HN_PIN_TX_EN)->BSRR = 1u << (16 + HN_PIN_TX_EN % 16);
    for (unsigned i = 0; i < HN_LEGS; ++i)
        port(de[i])->BSRR = 1u << (16 + de[i] % 16);
    pin_mode(HN_PIN_TX_EN, 1, 0);
    for (unsigned i = 0; i < HN_LEGS; ++i) pin_mode(de[i], 1, 0);
    RCC->APB1ENR1 |= RCC_APB1ENR1_PWREN;
    (void)RCC->APB1ENR1;
    PWR->CR3 |= PWR_CR3_UCPD_DBDIS;
    pin_mode(HN_PIN_ESTOP_AUX, 0, 0);
    pin_mode(HN_PIN_DOCK, 0, 0);
}

static bool wait_bits(volatile uint32_t *reg, uint32_t mask, uint32_t value)
{
    for (unsigned n = 0; n < 100000u; ++n)
        if ((*reg & mask) == value) return true;
    return false;
}

static bool clocks(void)
{
    // Reset clock HSI16. PLL M=2, N=16, R=2 gives 64 MHz PCLK1/2.
    RCC->CR |= RCC_CR_HSION;
    if (!wait_bits(&RCC->CR, RCC_CR_HSIRDY, RCC_CR_HSIRDY)) return false;
    MODIFY_REG(FLASH->ACR, FLASH_ACR_LATENCY, FLASH_ACR_LATENCY_3WS);
    if ((FLASH->ACR & FLASH_ACR_LATENCY) != FLASH_ACR_LATENCY_3WS) return false;
    RCC->PLLCFGR = RCC_PLLCFGR_PLLSRC_HSI | RCC_PLLCFGR_PLLM_0 |
                   (16u << RCC_PLLCFGR_PLLN_Pos) | RCC_PLLCFGR_PLLREN;
    RCC->CR |= RCC_CR_PLLON;
    if (!wait_bits(&RCC->CR, RCC_CR_PLLRDY, RCC_CR_PLLRDY)) return false;
    MODIFY_REG(RCC->CFGR, RCC_CFGR_SW, RCC_CFGR_SW_PLL);
    if (!wait_bits(&RCC->CFGR, RCC_CFGR_SWS, RCC_CFGR_SWS_PLL)) return false;
    MODIFY_REG(RCC->CCIPR, RCC_CCIPR_FDCANSEL, RCC_CCIPR_FDCANSEL_1);
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN | RCC_AHB1ENR_DMAMUX1EN;
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
    RCC->APB1ENR1 |= RCC_APB1ENR1_UART4EN | RCC_APB1ENR1_UART5EN |
                      RCC_APB1ENR1_USART3EN | RCC_APB1ENR1_FDCANEN;
    (void)RCC->APB1ENR1;
    return true;
}

// Used only for the short HAL init timeouts. No timer interrupt or callbacks.
uint32_t HAL_GetTick(void) { return DWT->CYCCNT / 64000u; }

static bool can_start(void)
{
    pin_mode(HN_PIN_CAN_RX, 2, 9); // PB12 only. Leave CAN_TX and STB untouched.
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    can.Instance = FDCAN2;
    // Fixture rates only. Nominal 500 kbit/s, data 2 Mbit/s, 16 tq per bit.
    can.Init = (FDCAN_InitTypeDef){
        .ClockDivider = FDCAN_CLOCK_DIV1, .FrameFormat = FDCAN_FRAME_FD_BRS,
        .Mode = FDCAN_MODE_BUS_MONITORING, .NominalPrescaler = 8, .NominalSyncJumpWidth = 1,
        .NominalTimeSeg1 = 12, .NominalTimeSeg2 = 3, .DataPrescaler = 2, .DataSyncJumpWidth = 1,
        .DataTimeSeg1 = 12, .DataTimeSeg2 = 3, .TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION
    };
    return HAL_FDCAN_Init(&can) == HAL_OK &&
           HAL_FDCAN_ConfigGlobalFilter(&can, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_REJECT,
                                       FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) == HAL_OK &&
           (FDCAN2->CCCR & FDCAN_CCCR_MON) && HAL_FDCAN_Start(&can) == HAL_OK &&
           wait_bits(&FDCAN2->CCCR, FDCAN_CCCR_INIT | FDCAN_CCCR_MON, FDCAN_CCCR_MON);
}

static bool lane_start(unsigned i)
{
    pin_mode(rx[i], 2, af[i]);
    uart[i]->BRR = 16u;
    uart[i]->CR3 = USART_CR3_DMAR;
    mux[i]->CCR = request[i];
    dma[i]->CPAR = (uint32_t)&uart[i]->RDR;
    dma[i]->CMAR = (uint32_t)ring[i];
    dma[i]->CNDTR = RING;
    dma[i]->CCR = DMA_CCR_MINC | DMA_CCR_CIRC | DMA_CCR_EN;
    uart[i]->CR1 = USART_CR1_RE | USART_CR1_UE;
    return wait_bits(&uart[i]->ISR, USART_ISR_REACK, USART_ISR_REACK);
}

static bool lane_poll(unsigned i)
{
    uint32_t flags = (DMA1->ISR >> (4*i)) & 15u;
    if ((uart[i]->ISR & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)) ||
        (flags & DMA_ISR_TEIF1) || (flags & 6u) == 6u) return false;
    DMA1->IFCR = (flags & 6u) << (4*i);
    unsigned end = (RING - dma[i]->CNDTR) % RING;
    // Keep an incomplete packet across polls. Search again one byte after a bad CRC.
    while ((end + RING - tail[i]) % RING >= GO_M8010_RX_LEN) {
        uint8_t frame[GO_M8010_RX_LEN];
        for (unsigned k = 0; k < sizeof frame; ++k)
            frame[k] = ring[i][(tail[i]+k) % RING];
        unsigned id = frame[2] & 15;
        if (id < 3 && go_m8010_is_feedback(frame)) {
            ++observation.count[i];
            observation.slots |= 1u << (3*i + id);
            tail[i] = (tail[i] + sizeof frame) % RING;
        } else {
            ++observation.rejected;
            tail[i] = (tail[i] + 1) % RING;
        }
    }
    return true;
}

static bool can_poll(void)
{
    if (FDCAN2->IR & (FDCAN_IR_RF0L | FDCAN_IR_BO)) return false;
    if (!(FDCAN2->RXF0S & FDCAN_RXF0S_F0FL)) return true;
    FDCAN_RxHeaderTypeDef h;
    hn_frame frame;
    hn_message message;
    if (HAL_FDCAN_GetRxMessage(&can, FDCAN_RX_FIFO0, &h, frame.data) != HAL_OK) return false;
    frame.id = h.Identifier;
    frame.len = HN_LEN;
    if (h.IdType != FDCAN_STANDARD_ID || h.RxFrameType != FDCAN_DATA_FRAME ||
        h.FDFormat != FDCAN_FD_CAN || h.DataLength != FDCAN_DLC_BYTES_64 ||
        !hn_decode(&frame, &message) || message.identity.board != HN_L3) {
        ++observation.rejected;
    } else {
        ++observation.can_count;
        observation.can_seq = message.seq;
    }
    return true;
}

__attribute__((noinline)) void rx_poll(void)
{
    observation.input = ((port(HN_PIN_ESTOP_AUX)->IDR >> (HN_PIN_ESTOP_AUX % 16)) & 1u) |
                        (((port(HN_PIN_DOCK)->IDR >> (HN_PIN_DOCK % 16)) & 1u) << 1);
    for (unsigned i = 0; i < HN_LEGS; ++i)
        if (!lane_poll(i)) { observation.fault = DMA_LOSS; return; }
    if (!can_poll()) observation.fault = CAN_LOSS;
}

void l3_main(void)
{
    isolate();
    if (!clocks()) observation.fault = CLOCK_FAULT;
    for (unsigned i = 0; !observation.fault && i < HN_LEGS; ++i)
        if (!lane_start(i)) observation.fault = UART_FAULT;
    if (!observation.fault && !can_start()) observation.fault = CAN_FAULT;
    while (!observation.fault) rx_poll();
    // Latch acquisition failure until reset. No automatic re-start, no output.
    for (;;) __WFI();
}
