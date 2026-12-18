#include "bluetooth.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

UART_HandleTypeDef huart1 = { .Instance = USART1 };
static uint32_t tick, primask;
static uint8_t *rx;
static const uint8_t *tx;
static uint16_t tx_size;
static uint8_t fail_rx;
uint32_t HAL_GetTick(void) { return tick; }
uint32_t __get_PRIMASK(void) { return primask; }
void __disable_irq(void) { primask = 1; }
void __set_PRIMASK(uint32_t state) { primask = state; }
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *u, uint8_t *p, uint16_t n)
{
    assert(u == &huart1 && n == 1);
    rx = p;
    return fail_rx ? HAL_ERROR : HAL_OK;
}
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *u)
{
    assert(u == &huart1);
    return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *u, const uint8_t *p, uint16_t n)
{
    assert(u == &huart1 && u->gState == HAL_UART_STATE_READY);
    u->gState = HAL_UART_STATE_BUSY_TX;
    tx = p;
    tx_size = n;
    return HAL_OK;
}
static void Inject(uint8_t value)
{
    *rx = value;
    HAL_UART_RxCpltCallback(&huart1);
}

int main(void)
{
    BluetoothByte b;
    assert(Bluetooth_Init() == HAL_OK);
    assert(!Bluetooth_Read(&b));
    tick = 123;
    Inject('F');
    tick = 900;
    assert(Bluetooth_Read(&b) && b.byte == 'F' && b.received_ms == 123);
    assert(!Bluetooth_Read(&b));
    for (unsigned int round = 0; round < 5; ++round) {
        for (unsigned int i = 0; i < 60; ++i) Inject((uint8_t)i);
        for (unsigned int i = 0; i < 60; ++i) {
            assert(Bluetooth_Read(&b) && b.byte == i);
        }
    }
    Inject('E');
    Bluetooth_Discard();
    assert(!Bluetooth_Read(&b));
    for (unsigned int i = 0; i < 64; ++i) Inject('F');
    assert(bluetooth_stats.rx_dropped == 1);
    assert(Bluetooth_PollFault());
    assert(!Bluetooth_Read(&b));
    Inject('S');
    assert(Bluetooth_Read(&b) && b.byte == 'S');
    huart1.ErrorCode = 8;
    HAL_UART_ErrorCallback(&huart1);
    assert(bluetooth_stats.uart_errors == 1 && bluetooth_stats.last_uart_error == 8);
    primask = 1;
    assert(Bluetooth_PollFault() && primask == 1);
    assert(!Bluetooth_PollFault());
    primask = 0;
    fail_rx = 1;
    Inject('R');
    assert(Bluetooth_PollFault());
    fail_rx = 0;
    assert(Bluetooth_PollFault());
    assert(!Bluetooth_PollFault());
    Bluetooth_Send("first");
    assert(tx_size == 5 && !memcmp(tx, "first", 5));
    Bluetooth_Send("overwrite?");
    assert(bluetooth_stats.tx_dropped == 1 && !memcmp(tx, "first", 5));
    huart1.gState = HAL_UART_STATE_READY;
    Bluetooth_Send("second");
    assert(tx_size == 6 && !memcmp(tx, "second", 6));
    puts("bluetooth: IRQ queue, timestamps, overflow, recovery and nonblocking TX OK");
    return 0;
}
