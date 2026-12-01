/*
 * IO board Modbus RTU slave on USART1, HAL side (modbus.h). The protocol is in mb_slave.c.
 */

#include "modbus.h"
#include <string.h>

static UART_HandleTypeDef *s_huart;
static mb_slave_t s_mb;

/* Reception: the HAL fills s_rx until the line goes idle; the ISR copies the frame to s_frame
 * and restarts at once. A frame that arrives before the main loop took the previous one is
 * dropped (one master that waits for each reply never does that). */
static uint8_t s_rx[MB_FRAME_MAX];
static uint8_t s_frame[MB_FRAME_MAX];
static volatile uint16_t s_frame_len;
static volatile uint8_t s_frame_ready;
static uint8_t s_tx[MB_FRAME_MAX];
static uint32_t s_last_valid; /* HAL_GetTick() of the last valid request */
static uint8_t s_wdt_armed;   /* outputs not yet switched off by the watchdog since that request */

uint16_t Modbus_Get_Inputs(void)
{
    uint16_t in = 0;
    if (IN0)  in |= 1u << 0;
    if (IN1)  in |= 1u << 1;
    if (IN2)  in |= 1u << 2;
    if (IN3)  in |= 1u << 3;
    if (IN4)  in |= 1u << 4;
    if (IN5)  in |= 1u << 5;
    /* IN6: no pin (PA9 is USART1 TX) */
    if (IN7)  in |= 1u << 7;
    /* IN8: no pin (PA10 is USART1 RX) */
    if (IN9)  in |= 1u << 9;
    if (IN10) in |= 1u << 10;
    if (IN11) in |= 1u << 11;
    if (IN12) in |= 1u << 12;
    if (IN13) in |= 1u << 13;
    if (IN14) in |= 1u << 14;
    if (IN15) in |= 1u << 15;
    return in;
}

static void write_outputs(uint16_t b)
{
    OUT0((b >> 0) & 1);
    OUT1((b >> 1) & 1);
    OUT2((b >> 2) & 1);
    OUT3((b >> 3) & 1);
    OUT4((b >> 4) & 1);
    OUT5((b >> 5) & 1);
    OUT6((b >> 6) & 1);
    OUT7((b >> 7) & 1);
    OUT8((b >> 8) & 1);
    OUT9((b >> 9) & 1);
    OUT10((b >> 10) & 1);
    OUT11((b >> 11) & 1);
    OUT12((b >> 12) & 1);
    OUT13((b >> 13) & 1);
    OUT14((b >> 14) & 1);
    OUT15((b >> 15) & 1);
}

static void rx_start(void)
{
    (void)HAL_UARTEx_ReceiveToIdle_IT(s_huart, s_rx, sizeof(s_rx));
}

void Modbus_Init(UART_HandleTypeDef *huart, uint8_t slave_id)
{
    s_huart = huart;
    s_mb.id = slave_id;
    s_mb.read_inputs = Modbus_Get_Inputs;
    s_mb.write_outputs = write_outputs;
    mb_slave_init(&s_mb);
    s_frame_ready = 0;
    s_wdt_armed = 0;
    rx_start();
}

void Modbus_Process(void)
{
    if (s_frame_ready) {
        bool valid;
        const int n = mb_slave_frame(&s_mb, s_frame, s_frame_len, s_tx, &valid);
        s_frame_ready = 0;
        if (valid) {
            s_last_valid = HAL_GetTick();
            s_wdt_armed = 1;
        }
        if (n > 0) {
            /* RS485: set the transceiver's DE pin here and clear it after the transmission. */
            (void)HAL_UART_Transmit(s_huart, s_tx, (uint16_t)n, 20);
        }
    }
    if (s_wdt_armed && s_mb.wdt_ms != 0 && HAL_GetTick() - s_last_valid >= s_mb.wdt_ms) {
        s_wdt_armed = 0; /* once: the master may switch them on again */
        mb_slave_wdt_trip(&s_mb);
    }
}

/* Line idle (end of frame) or buffer full. Overrides the HAL weak function. */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
    if (huart != s_huart) {
        return;
    }
    if (!s_frame_ready && size > 0) {
        memcpy(s_frame, s_rx, size);
        s_frame_len = size;
        s_frame_ready = 1;
    }
    rx_start();
}

/* Line noise or overrun: the HAL may have stopped the reception; start it again. */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart != s_huart) {
        return;
    }
    if (huart->RxState == HAL_UART_STATE_READY) {
        rx_start();
    }
}
