#include "bluetooth.h"
#include "usart.h"
#include <string.h>

#define RX_SIZE 64U
#define TX_SIZE 160U

volatile BluetoothStats bluetooth_stats;
static volatile BluetoothByte rx_queue[RX_SIZE];
static volatile uint16_t head, tail;
static uint8_t rx_byte;
static volatile uint8_t rx_fault;
static uint8_t tx_buffer[TX_SIZE];

HAL_StatusTypeDef Bluetooth_Init(void)
{
    head = tail = 0U;
    rx_fault = 0U;
    return HAL_UART_Receive_IT(&huart1, &rx_byte, 1U);
}

void Bluetooth_Discard(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    tail = head;
    __set_PRIMASK(primask);
}

uint8_t Bluetooth_PollFault(void)
{
    uint8_t fault;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    fault = rx_fault;
    if (fault != 0U) {
        (void)HAL_UART_AbortReceive(&huart1);
        tail = head;
        rx_fault = 0U;
        if (HAL_UART_Receive_IT(&huart1, &rx_byte, 1U) != HAL_OK) rx_fault = 1U;
    }
    __set_PRIMASK(primask);
    return fault;
}

uint8_t Bluetooth_Read(BluetoothByte *byte)
{
    if (tail == head) return 0U;
    byte->byte = rx_queue[tail].byte;
    byte->received_ms = rx_queue[tail].received_ms;
    tail = (uint16_t)((tail + 1U) % RX_SIZE);
    return 1U;
}

void Bluetooth_Send(const char *message)
{
    size_t size = strlen(message);
    if (size >= TX_SIZE || huart1.gState != HAL_UART_STATE_READY) {
        bluetooth_stats.tx_dropped++;
        return;
    }
    memcpy(tx_buffer, message, size);
    if (HAL_UART_Transmit_IT(&huart1, tx_buffer, (uint16_t)size) != HAL_OK) {
        bluetooth_stats.tx_dropped++;
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart->Instance == USART1) {
        uint16_t next = (uint16_t)((head + 1U) % RX_SIZE);
        bluetooth_stats.rx_bytes++;
        if (next == tail) {
            bluetooth_stats.rx_dropped++;
            rx_fault = 1U;
        } else {
            rx_queue[head].byte = rx_byte;
            rx_queue[head].received_ms = HAL_GetTick();
            head = next;
        }
        if (HAL_UART_Receive_IT(uart, &rx_byte, 1U) != HAL_OK) rx_fault = 1U;
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart->Instance == USART1) {
        bluetooth_stats.uart_errors++;
        bluetooth_stats.last_uart_error = uart->ErrorCode;
        rx_fault = 1U;
    }
}
