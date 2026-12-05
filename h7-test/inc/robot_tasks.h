#pragma once

#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

#include "robot.h"
#include "launch_task.h"
#include "motor_task.h"
#include "debug_task.h"
#include "jetson_orin.h"
#include "bsp_serial.h"
#include "bsp_daemon.h"
#include "buzzer.h"
#include "led.h"
#include "remote.h"

#include "flysky_controller.h"

#include "bsp_can.h"

extern void IMU_Task(void const *pvParameters);

// osThreadId imu_task_handle;
// osThreadId robot_command_task_handle;
// osThreadId motor_task_handle;
// osThreadId ui_task_handle;
// osThreadId debug_task_handle;
// osThreadId jetson_orin_task_handle;
// osThreadId daemon_task_handle;

TaskHandle_t buzzer_task_handle;
TaskHandle_t heartbeat_led_task_handle;
TaskHandle_t remote_task_handle;
TaskHandle_t referee_task_handle;
TaskHandle_t motor_task_handle;
TaskHandle_t robot_command_task_handle;

TaskHandle_t can_rx_task_handle;
TaskHandle_t can_restart_task_handle;
TaskHandle_t imu_task_handle;

extern CAN_Instance_t *g_buses[3];



void Robot_Tasks_UI(void const *argument);
void Robot_Tasks_Debug(void const *argument);
void Robot_Tasks_Jetson_Orin(void const *argument);
void Robot_Tasks_Daemon(void const *argument);

void Robot_Tasks_Robot_Command(void *argument);
void Robot_Tasks_Motor(void *argument);
void Robot_Tasks_Buzzer(void *argument);
void Robot_Tasks_LED(void *argument);
void Robot_Tasks_Remote(void *argument);
void Robot_Tasks_Referee(void *argument);
void Robot_Tasks_CAN_Rx(void *argument);
void Robot_Tasks_CAN_Restart(void *argument);
void Robot_Tasks_IMU(void *argument);


void Robot_Tasks_Start()
{
    // osThreadDef(imu_task, Robot_Tasks_IMU, osPriorityAboveNormal, 0, 1024);
    // imu_task_handle = osThreadCreate(osThread(imu_task), NULL);

    // osThreadDef(motor_task, Robot_Tasks_Motor, osPriorityAboveNormal, 0, 256);
    // motor_task_handle = osThreadCreate(osThread(motor_task), NULL);

    // osThreadDef(robot_command_task, Robot_Tasks_Robot_Command, osPriorityAboveNormal, 0, 256);
    // robot_command_task_handle = osThreadCreate(osThread(robot_command_task), NULL);

    // osThreadDef(ui_task, Robot_Tasks_UI, osPriorityAboveNormal, 0, 256);
    // ui_task_handle = osThreadCreate(osThread(ui_task), NULL);

    // osThreadDef(debug_task, Robot_Tasks_Debug, osPriorityIdle, 0, 256);
    // debug_task_handle = osThreadCreate(osThread(debug_task), NULL);

    // osThreadDef(jetson_orin_task, Robot_Tasks_Jetson_Orin, osPriorityAboveNormal, 0, 256);
    // jetson_orin_task_handle = osThreadCreate(osThread(jetson_orin_task), NULL);

    // osThreadDef(daemon_task, Robot_Tasks_Daemon, osPriorityAboveNormal, 0, 256);
    // daemon_task_handle = osThreadCreate(osThread(daemon_task), NULL);

    const osThreadAttr_t buzzer_task_attr = {
        .name = "buzzer_task",
        .priority = osPriorityLow,
        .stack_size = 2048
    };
    buzzer_task_handle = osThreadNew(Robot_Tasks_Buzzer, NULL, &buzzer_task_attr);

    const osThreadAttr_t heartbeat_task_attr = {
        .name = "heartbeat_task",
        .priority = osPriorityLow,
        .stack_size = 512
    };
    heartbeat_led_task_handle = osThreadNew(Robot_Tasks_LED, NULL, &heartbeat_task_attr);

    const osThreadAttr_t motor_task_attr = {
        .name = "motor_task",
        .priority = osPriorityHigh,
        .stack_size = 512
    };
    motor_task_handle = osThreadNew(Robot_Tasks_Motor, NULL, &motor_task_attr);

    const osThreadAttr_t robot_command_task_attr = {
        .name = "robot_command_task",
        .priority = osPriorityHigh2,
        .stack_size = 1024
    };
    motor_task_handle = osThreadNew(Robot_Tasks_Robot_Command, NULL, &robot_command_task_attr);

    const osThreadAttr_t remote_task_attr = {
        .name = "remote_task",
        .priority = osPriorityHigh,
        .stack_size = 512
    };
    remote_task_handle = osThreadNew(Robot_Tasks_Remote, NULL, &remote_task_attr);

    // Referee_System_Init() is disabled; do not start its task until it is initialized.
    // const osThreadAttr_t referee_task_attr = {
    //     .name = "referee_task",
    //     .priority = osPriorityHigh,
    //     .stack_size = 512
    // };
    // referee_task_handle = osThreadNew(Robot_Tasks_Referee, NULL, &referee_task_attr);

    const osThreadAttr_t can_rx_task_attr = {
        .name = "can_rx_task",
        .priority = osPriorityHigh,
        .stack_size = 1024
    };
    can_rx_task_handle = osThreadNew(Robot_Tasks_CAN_Rx, NULL, &can_rx_task_attr);

    const osThreadAttr_t can_restart_task_attr = {
        .name = "can_restart_task",
        .priority = osPriorityHigh,
        .stack_size = 512
    };
    can_restart_task_handle = osThreadNew(Robot_Tasks_CAN_Restart, NULL, &can_restart_task_attr);

    const osThreadAttr_t imu_task_attr = {
        .name = "imu_task",
        .priority = osPriorityHigh,
        .stack_size = 512
    };
    imu_task_handle = osThreadNew(Robot_Tasks_IMU, NULL, &imu_task_attr);
}

void Robot_Tasks_CAN_Restart(void * argument) {
    extern CAN_Instance_t *g_buses[3];
    const TickType_t restart_poll_interval = pdMS_TO_TICKS(10);

    while (1) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        bool restarting;

        do {
            restarting = false;

            for (uint8_t i = 0; i < 3; i++) {
                CAN_Instance_t *bus = g_buses[i];

                if (bus == NULL) {
                    continue;
                }

                if (bus->state == CAN_STATE_BUS_OFF) {
                    CAN_Begin_Restart(bus);
                }
                else if (bus->state == CAN_STATE_RESTARTING) {
                    CAN_Poll_Restart(bus);

                    if (bus->state == CAN_STATE_RESTARTING) {
                        restarting = true;
                    }
                }
            }

            // Wait briefly, but remain responsive to new Bus-Off events.
            if (restarting) {
                ulTaskNotifyTake(pdTRUE, restart_poll_interval);
            }

        } while (restarting);
    }
}

void Robot_Tasks_Buzzer(void *argument)
{
    Melody_t system_init_melody = {
        .notes = SYSTEM_INITIALIZING,
        .loudness = .01f,
        .note_num = SYSTEM_INITIALIZING_NOTE_NUM,
    };
    Buzzer_Play_Melody(&system_init_melody);
    vTaskDelay(pdMS_TO_TICKS(1));
    vTaskDelete(NULL);

    // Melody_t megalovania_melody = {
    //     .notes = MEGALOVANIA_MOTIF,
    //     .loudness = 0.01f,
    //     .note_num = MEGALOVANIA_MOTIF_NOTE_NUM,
    // };
    // Buzzer_Play_Melody(&megalovania_melody);
    // vTaskDelay(pdMS_TO_TICKS(1));

    // TODO utilize buzzer to indicate system status rather than just init
    // while (1) {
    //     // Buzzer_Play_Melody(&goat_theme_melody);
    //     if (g_remote.controller.right_switch == MID) {
    //         // Play melody when switched to position 1
    //         Buzzer_Play_Melody(&goat_theme_melody);
    //         vTaskDelay(pdMS_TO_TICKS(1));
    //     }
    //     // Buzzer_Play_Melody(&goat_theme_melody);
        
    // } // INF loop so that no weird returns happen
    // vTaskSuspend(NULL);
}

void Robot_Tasks_LED(void *argument) {
    LED_Start(); // TODO: Move RTOS stuff to here
}

void Robot_Tasks_Remote(void *argument) {
    portTickType xLastWakeTime;
    xLastWakeTime = xTaskGetTickCount();
    const TickType_t TimeIncrement = pdMS_TO_TICKS(1);
    if (!UART_Register(&uart5_instance, &huart5, (uint8_t*) uart5_rx_buffers, CONTROLLER_BUFFER_LEN)) {
        Error_Handler();
    }
    while (1)
    {
        Controller_Buffer_Process(); // TODO: Change this to one in robot.c
        vTaskDelayUntil(&xLastWakeTime, TimeIncrement);

    }
}

void Robot_Tasks_Referee(void *argument) {
    portTickType xLastWakeTime;
    xLastWakeTime = xTaskGetTickCount();
    const TickType_t TimeIncrement = pdMS_TO_TICKS(1);
    UART_Register(&uart1_instance, &huart1, (uint8_t*) uart1_rx_buffers, 18);
    while (1)
    {
        // Add UI here
        Referee_Buffer_Process();
        vTaskDelayUntil(&xLastWakeTime, TimeIncrement);

    }
}

void Robot_Tasks_CAN_Rx(void *argument) {
    portTickType xLastWakeTime;
    xLastWakeTime = xTaskGetTickCount();
    const TickType_t TimeIncrement = pdMS_TO_TICKS(1);
    CAN_RxMessage_t incomingMsg;
    extern QueueHandle_t CAN_RxQueue;

    while (true) {
        // Sleep until any of the three FDCANs receives a message
        if (xQueueReceive(CAN_RxQueue, &incomingMsg, portMAX_DELAY) == pdPASS) {
            
            // Extract the bus pointer that the ISR tagged the message with
            CAN_Instance_t *bus = incomingMsg.bus;
            
            // Iterate only through the devices registered to that specific bus
            for (uint8_t i = 0; i < bus->device_count; i++) {
                if (bus->registered_devices[i]->rx_id == incomingMsg.header.Identifier) {
                    
                    // Copy data and execute callback
                    memcpy(bus->registered_devices[i]->rx_buffer, incomingMsg.data, 8);
                    
                    if (bus->registered_devices[i]->callback != NULL) {
                        bus->registered_devices[i]->callback(bus->registered_devices[i]);
                    }
                    break; // Found the motor, stop searching
                }
            }
        }
        vTaskDelayUntil(&xLastWakeTime, TimeIncrement);
    }
}

void Robot_Tasks_Robot_Command(void *argument)
{
    portTickType xLastWakeTime;
    xLastWakeTime = xTaskGetTickCount();
    const TickType_t TimeIncrement = pdMS_TO_TICKS(2);
    while (1)
    {
        Robot_Command_Loop();
        vTaskDelayUntil(&xLastWakeTime, TimeIncrement);
    }
}

void Robot_Tasks_IMU(void *argument)
{
    IMU_Task(argument);
}

void Robot_Tasks_Motor(void *argument)
{
    portTickType xLastWakeTime;
    xLastWakeTime = xTaskGetTickCount();
    const TickType_t TimeIncrement = pdMS_TO_TICKS(1);
    while (1)
    {
        Motor_Task_Loop();
        vTaskDelayUntil(&xLastWakeTime, TimeIncrement);
    }
}

void Robot_Tasks_UI(void const *argument)
{
    portTickType xLastWakeTime;
    xLastWakeTime = xTaskGetTickCount();
    const TickType_t TimeIncrement = pdMS_TO_TICKS(1);
    while (1)
    {
        // UI_Task_Loop();
        vTaskDelayUntil(&xLastWakeTime, TimeIncrement);
    }
}

void Robot_Tasks_Debug(void const *argument)
{
    portTickType xLastWakeTime;
    xLastWakeTime = xTaskGetTickCount();
    const TickType_t TimeIncrement = pdMS_TO_TICKS(DEBUG_PERIOD);
    while (1)
    {
        Debug_Task_Loop();
        vTaskDelayUntil(&xLastWakeTime, TimeIncrement);
    }
}

void Robot_Tasks_Jetson_Orin(void const *argument)
{
    portTickType xLastWakeTime;
    xLastWakeTime = xTaskGetTickCount();
    const TickType_t TimeIncrement = pdMS_TO_TICKS(JETSON_ORIN_PERIOD);
    while (1)
    {
        Jetson_Orin_Send_Data();
        vTaskDelayUntil(&xLastWakeTime, TimeIncrement);
    }
}

void Robot_Tasks_Daemon(void const *argument)
{
    portTickType xLastWakeTime;
    xLastWakeTime = xTaskGetTickCount();
    const TickType_t TimeIncrement = pdMS_TO_TICKS(DAEMON_PERIOD);
    while (1)
    {
        Daemon_Task_Loop();
        vTaskDelayUntil(&xLastWakeTime, TimeIncrement);
    }
}
