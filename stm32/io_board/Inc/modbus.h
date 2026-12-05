/*
 * IO board Modbus RTU slave on USART1 (HAL side): frame reception, the communication watchdog
 * and the IN/OUT pins of the board. The register map is in mb_slave.h.
 *
 * A frame ends when the line goes idle (USART IDLE flag, HAL_UARTEx_ReceiveToIdle_IT): at
 * 115200 baud the reply starts about 0.1 ms after the last byte of the request instead of
 * waiting for a timer tick.
 *
 * OUT13 and OUT15 show the serial line (user, 2026-12-05): OUT13 blinks while the board sends (TX),
 * OUT15 while it receives (RX, valid or not), 10 times a second with the master running. They are not
 * outputs of the master any more: bits 13 and 15 of OUTPUTS and coils 13 and 15 can be written and read
 * back but do nothing.
 */

#ifndef __MODBUS_H
#define __MODBUS_H

#include "main.h"
#include "mb_slave.h"

#define MODBUS_SLAVE_ID 1

/** Outputs off, reception started. Call after MX_USART1_UART_Init(). */
void Modbus_Init(UART_HandleTypeDef *huart, uint8_t slave_id);

/** Handle a received frame and run the watchdog: call from the main loop, without long delays. */
void Modbus_Process(void);

/** IN0..IN15 pin levels (bit n = INn; IN6 and IN8 do not exist and read 0). */
uint16_t Modbus_Get_Inputs(void);

#endif /* __MODBUS_H */
