#ifndef BSP_UART_H
#define BSP_UART_H

#include "usart.h"
// #include "stm32h7xx_hal_usart.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "semphr.h"

#define UART_BLOCKING (0b00000000)
#define UART_IT (0b00000001)
#define UART_DMA (0b00000010)

#define UART_RX_BUF_COUNT (2)
#define UART_MSG_QUEUE_SIZE (3)

#define UART1_PAYLOAD_LEN (273)
#define UART2_PAYLOAD_LEN (25)
#define UART3_PAYLOAD_LEN (25)
#define UART5_PAYLOAD_LEN (25)
#define UART7_PAYLOAD_LEN (25)
#define UART10_PAYLOAD_LEN (25)

typedef struct {
    volatile uint32_t last_error_code;     // Stores the raw HAL error bitmask
    volatile uint32_t total_errors;        // Total number of times the callback fired
    volatile uint32_t err_parity;          // PE: Hardware parity mismatch
    volatile uint32_t err_overrun;         // ORE: CPU/DMA was too slow, bytes were dropped
    volatile uint32_t err_framing;         // FE: Noise or baud rate mismatch broke the stop bit
    volatile uint32_t err_noise;           // NE: Hardware detected noise on the RX line
    volatile uint32_t err_dma;             // DMA-specific transfer errors
    volatile uint32_t err_misaligned;      // Detected fragmented data

    volatile uint32_t rx_restart_failures; // HAL refused to (re)start DMA receive
} UART_Error_t;

// Message to be sent through FreeRTOS Queue
typedef struct {
    uint8_t* payload;
    uint16_t length;
} UART_Message_t;

// Each DMA packet has its UART's capacity and a 32-byte-aligned stride.
#define UART_PACKET_TYPE(name, length) \
    typedef struct { uint8_t data[length]; } __attribute__((aligned(32))) name

UART_PACKET_TYPE(UART1_Packet_t, UART1_PAYLOAD_LEN);
UART_PACKET_TYPE(UART2_Packet_t, UART2_PAYLOAD_LEN);
UART_PACKET_TYPE(UART3_Packet_t, UART3_PAYLOAD_LEN);
UART_PACKET_TYPE(UART5_Packet_t, UART5_PAYLOAD_LEN);
UART_PACKET_TYPE(UART7_Packet_t, UART7_PAYLOAD_LEN);
UART_PACKET_TYPE(UART10_Packet_t, UART10_PAYLOAD_LEN);
#undef UART_PACKET_TYPE

typedef struct _UART_Instance
{
    UART_HandleTypeDef *uart_handle;

    // Error handling
    UART_Error_t errors;

    // FreeRTOS
    QueueHandle_t msg_queue;
    StaticQueue_t queue_cb; // Holds queue state
    UART_Message_t *message_slots;
    volatile uint8_t slot_in_use[UART_MSG_QUEUE_SIZE];

    // TX synchronization
    SemaphoreHandle_t tx_complete_sem;
    SemaphoreHandle_t tx_mutex;

    // RX buffer tracking
    uint8_t *rx_buffers[UART_RX_BUF_COUNT];
    uint16_t rx_buffer_size;
    uint8_t active_buffer_index;
    uint16_t read_ptr;

    uint8_t is_initialized;
} UART_Instance_t;

// void UART_Service_Init(UART_Instance_t *uart_insatce); -- was used for restarting UART, not needed anymore

uint8_t UART_Register(UART_Instance_t *uart_instance, UART_HandleTypeDef *huart, uint8_t *rx_buffer_block, uint16_t rx_buffer_size);

uint8_t UART_Transmit(UART_Instance_t *instance, uint8_t *tx_buffer, uint16_t tx_buffer_len, TickType_t timeout);

uint8_t UART_Restart_Rx(UART_Instance_t *uart_instance);

// Release a received message's static payload slot after it has been copied/processed.
void UART_Message_Release(UART_Instance_t *uart_instance, const UART_Message_t *message);

/* Statically Allocated UART buffers and message queues */

extern UART_Instance_t uart1_instance;
extern UART1_Packet_t uart1_rx_buffers[UART_RX_BUF_COUNT];
extern uint8_t uart1_payload_queue[UART_MSG_QUEUE_SIZE][UART1_PAYLOAD_LEN];
extern UART_Message_t uart1_message_queue[UART_MSG_QUEUE_SIZE];

extern UART_Instance_t uart2_instance; // RS458
extern UART2_Packet_t uart2_rx_buffers[UART_RX_BUF_COUNT];
extern uint8_t uart2_payload_queue[UART_MSG_QUEUE_SIZE][UART2_PAYLOAD_LEN];
extern UART_Message_t uart2_message_queue[UART_MSG_QUEUE_SIZE];

extern UART_Instance_t uart3_instance; // RS458
extern UART3_Packet_t uart3_rx_buffers[UART_RX_BUF_COUNT];
extern uint8_t uart3_payload_queue[UART_MSG_QUEUE_SIZE][UART3_PAYLOAD_LEN];
extern UART_Message_t uart3_message_queue[UART_MSG_QUEUE_SIZE];

extern UART_Instance_t uart5_instance;
extern UART5_Packet_t uart5_rx_buffers[UART_RX_BUF_COUNT];
extern uint8_t uart5_payload_queue[UART_MSG_QUEUE_SIZE][UART5_PAYLOAD_LEN];
extern UART_Message_t uart5_message_queue[UART_MSG_QUEUE_SIZE];

extern UART_Instance_t uart7_instance;
extern UART7_Packet_t uart7_rx_buffers[UART_RX_BUF_COUNT];
extern uint8_t uart7_payload_queue[UART_MSG_QUEUE_SIZE][UART7_PAYLOAD_LEN];
extern UART_Message_t uart7_message_queue[UART_MSG_QUEUE_SIZE];

extern UART_Instance_t uart10_instance;
extern UART10_Packet_t uart10_rx_buffers[UART_RX_BUF_COUNT];
extern uint8_t uart10_payload_queue[UART_MSG_QUEUE_SIZE][UART10_PAYLOAD_LEN];
extern UART_Message_t uart10_message_queue[UART_MSG_QUEUE_SIZE];

#endif // BSP_UART_H
