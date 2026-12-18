#ifndef APP_BLUETOOTH_H
#define APP_BLUETOOTH_H

#include "stm32f1xx_hal.h"

typedef struct {
    uint8_t byte;
    uint32_t received_ms;
} BluetoothByte;

typedef struct {
    uint32_t rx_bytes, rx_dropped, uart_errors, last_uart_error, tx_dropped;
} BluetoothStats;

extern volatile BluetoothStats bluetooth_stats;
HAL_StatusTypeDef Bluetooth_Init(void);
/* Main-loop only. Errors/overflow discard buffered bytes and report a fault. */
uint8_t Bluetooth_PollFault(void);
uint8_t Bluetooth_Read(BluetoothByte *byte);
void Bluetooth_Discard(void);
/* Nonblocking; skips a status message if a previous one is still sending. */
void Bluetooth_Send(const char *message);

#endif
