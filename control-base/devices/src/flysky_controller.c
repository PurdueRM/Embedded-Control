/**
  ******************************************************************************
  * @file    flysky_controller.c
  * @brief   This file contains the driver functions for the Flysky FS-I6X controller
  ******************************************************************************
*/

#include "flysky_controller.h"
#include "bsp_uart.h"
#include "bsp_daemon.h"
#include <memory.h>

Fs_Controller_t g_controller;

UART_Instance_t* g_controller_uart;
Daemon_Instance_t* g_controller_daemon;

uint8_t controller_buffer[CONTROLLER_BUFFER_LEN];

/**
 * @brief Callback for daemon timeout
 */

static void Controller_Timeout_Callback() {//secret message
    memset(&g_controller, 0, sizeof(g_controller)); // online_flag = 0 and no stale inputs
    UART_Restart_Rx(g_controller_uart);
}

/**
 * @brief Flysky Remote initialization
 *
 * @param huart Flysky Remote UART handle (uart5 on h7)
 */
Fs_Controller_t* Controller_Init() {
    g_controller_uart = &uart5_instance;
    g_controller.online_flag = CONTROLLER_OFFLINE;
    g_controller_daemon = Daemon_Register(20, 20, Controller_Timeout_Callback);
    return &g_controller;
}

/**
 * @brief Decode the buffer received from the FS-IA6B receiver to g_controller
 */
void Controller_Buffer_Process() {
    UART_Message_t received_msg;
    
    const TickType_t failsafe_timeout = pdMS_TO_TICKS(20); // 20 ms

    if (xQueueReceive(uart5_instance.msg_queue, &received_msg, failsafe_timeout) == pdTRUE) {
        if (received_msg.length != CONTROLLER_BUFFER_LEN) {
            UART_Message_Release(&uart5_instance, &received_msg);
            return;
        }
        memcpy(controller_buffer, (void*) received_msg.payload, CONTROLLER_BUFFER_LEN);
        UART_Message_Release(&uart5_instance, &received_msg);

        // SBUS byte 23 reports lost frames (bit 2) and failsafe (bit 3).
        if (controller_buffer[23] & 0x0C) {
            memset(&g_controller, 0, sizeof(g_controller));
            g_controller.online_flag = CONTROLLER_OFFLINE;
            return;
        }

        Fs_Controller_t temp = { 0 };
        SBUS_TO_CONT(controller_buffer, &temp);

        taskENTER_CRITICAL(); // DODO TODO: MAKE BETTER
        memcpy(&g_controller, &temp, sizeof(Fs_Controller_t));
        taskEXIT_CRITICAL(); 

        g_controller.online_flag = CONTROLLER_ONLINE;
        Daemon_Reload(g_controller_daemon);
    } else { // Receive timed out --> controller is disconnected
        memset(&g_controller, 0, sizeof(g_controller));
        //g_controller.online_flag = CONTROLLER_OFFLINE;
        // The daemon task is currently disabled; recover from a failed DMA rearm here.
        UART_Restart_Rx(g_controller_uart);
    }
}

/**
 * @brief  Convert the recieved SBUS message into usable controller inputs
 * @param  sbus_buf: pointer to an array that contains the information of the received message.
 * @param  flysky_controller: pointer to a Controller_t structure that contains the information
 *         for the flysky FS-I6X controller state.
 * @retval none 
 */

void SBUS_TO_CONT(volatile const uint8_t* sbus_buf, Fs_Controller_t* flysky_controller) {
    if (sbus_buf == NULL || flysky_controller == NULL) {
        return;
    }

    flysky_controller->left_stick.x = (sbus_buf[1] | (sbus_buf[2] << 8)) & 0x7ff;
    flysky_controller->right_stick.y = ((sbus_buf[2] >> 3) | (sbus_buf[3] << 5)) & 0x7ff;
    flysky_controller->left_stick.y = ((sbus_buf[3] >> 6) | (sbus_buf[4] << 2) | (sbus_buf[5] << 10)) & 0x07ff;
    flysky_controller->right_stick.x = ((sbus_buf[5] >> 1) | (sbus_buf[6] << 7)) & 0x07ff;
    flysky_controller->switch_one = ((sbus_buf[6] >> 4) | (sbus_buf[7] << 4)) & 0x07ff;
    flysky_controller->switch_two = ((sbus_buf[7] >> 7) | (sbus_buf[8] << 1) | (sbus_buf[9] << 9)) & 0x07ff;
    flysky_controller->dial_one = ((sbus_buf[9] >> 2) | (sbus_buf[10] << 6)) & 0x07ff;
    flysky_controller->dial_two = ((sbus_buf[10] >> 5) | (sbus_buf[11] << 8)) & 0x07ff;
    flysky_controller->switch_three = (sbus_buf[12] | (sbus_buf[13] << 8)) & 0x07ff;
    flysky_controller->switch_four = ((sbus_buf[13] >> 3) | (sbus_buf[14] << 5)) & 0x07ff;

    flysky_controller->online_flag = CONTROLLER_ONLINE;
}
