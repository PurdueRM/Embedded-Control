/**
 ******************************************************************************
 * @file    flysky_controller.h
 * @brief   This is the header file for flysky_controller.c
 ******************************************************************************
 */
#ifndef ___FLYSKY_CONTROLLER_H
#define ___FLYSKY_CONTROLLER_H

#include <stdint.h>
#include "bsp_uart.h"

#define CONTROLLER_ONLINE (1)
#define CONTROLLER_OFFLINE (0)
#define CONTROLLER_BUFFER_LEN (25)

typedef enum Fs_Switch {
    FsUP=240,
    FsMID=0,
    FsDOWN=15,
} Fs_Switch_t;

typedef struct Fs_Joystick {
    uint16_t x;
    uint16_t y;
} Fs_Joystick_t;

typedef struct Fs_Controller {
    Fs_Joystick_t left_stick;
    Fs_Joystick_t right_stick;
    Fs_Switch_t switch_one;
    Fs_Switch_t switch_two;
    uint16_t dial_one;
    uint16_t dial_two;
    Fs_Switch_t switch_three;
    Fs_Switch_t switch_four;
    uint8_t online_flag;
} Fs_Controller_t;

extern Fs_Controller_t g_controller;

void SBUS_TO_CONT(volatile const uint8_t *sbus_buf, Fs_Controller_t *flysky_controller);
void Controller_Buffer_Process();
Fs_Controller_t* Controller_Init();

#endif /* ___FLYSKY_CONTROLLER_H */