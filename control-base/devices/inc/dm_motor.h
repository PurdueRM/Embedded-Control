#ifndef DM_MOTOR_H
#define DM_MOTOR_H

#include <stdint.h>
#include "bsp_can.h"
#include "motor.h"

#define P_MAX 12.5f
#define V_MAX 30.0f
#define T_MAX 10.0f
#define KP_MIN 0.0f
#define KP_MAX 500.0f
#define KD_MIN 0.0f
#define KD_MAX 5.0f

#define P_MAX_4340 30.0f
#define V_MAX_4340 30.0f
#define T_MAX_4340 28.0f
#define KP_MIN_4340 0.0f
#define KP_MAX_4340 500.0f
#define KD_MIN_4340 0.0f
#define KD_MAX_4340 5.0f

#define P_MAX_8009 12.5f
#define V_MAX_8009 45.0f
#define T_MAX_8009 54.0f
#define KP_MIN_8009 0.0f
#define KP_MAX_8009 500.0f
#define KD_MIN_8009 0.0f
#define KD_MAX_8009 5.0f

#define P_MAX_10010 12.5f
#define V_MAX_10010 20.0f
#define T_MAX_10010 200.0f
#define KP_MIN_10010 0.0f
#define KP_MAX_10010 500.0f
#define KD_MIN_10010 0.0f
#define KD_MAX_10010 5.0f


#define DM_MOTOR_MIT (0)
#define DM_MOTOR_POS_VEL (1)
#define DM_MOTOR_VEL (2)

#define DM_MOTOR_ZERO_CURRENT (0)
#define DM_MOTOR_HARDWARE_DISABLE (1)

#define DM_MOTOR_SEND_PENDING   (1 << 0)
#define DM_MOTOR_ENABLE_PENDING (1 << 1)
#define DM_MOTOR_DISABLE_PENDING (1 << 2)
#define DM_MOTOR_MODE_PENDING (1 << 3)
#define DM_MOTOR_DISABLED (0x0)
#define DM_MOTOR_ENABLED (0x1)
#define DM_MOTOR_OVER_VOLTAGE (0x8)
#define DM_MOTOR_UNDER_VOLTAGE (0x9)
#define DM_MOTOR_OVER_CURRENT (0xA)
#define DM_MOTOR_MOS_OVER_TEMP (0xB)
#define DM_MOTOR_ROTOR_OVER_TEMP (0xC)
#define DM_MOTOR_LOST_COMM (0xD)
#define DM_MOTOR_OVERLOAD (0xE)

typedef struct
{
    uint8_t id;
    uint8_t state;
    uint16_t pos_int;
    uint16_t vel_int;
    uint16_t torq_int;
    Motor_Reversal_t motor_reversal;

    float pos;        // Wrapped robot position [-pi, pi) (rad), including reversal, gearing and offset
    float pos_raw;    // Wrapped motor position (rad), without coordinate conversion
    float pos_offset; // Robot position at motor zero (rad)
    float vel;        // Robot velocity (rad/s), including reversal and gearing
    float torq;       // Ideal robot output torque (Nm), including reversal and gearing
    float gear_ratio; // Positive robot angle / motor-reported angle
    // Positive CAN mapping limits in motor coordinates.
    float p_max;
    float v_max;
    float t_max;
    uint16_t t_mos;
    uint16_t t_rotor;
    float prev_pos_raw;
    float pos_unwrapped;
    uint8_t position_initialized;
    uint8_t pos_init_prev;


} DM_Motor_Stats_t;

typedef struct _DM_Motor_Config {
    uint8_t can_bus;
    uint8_t control_mode;
    uint32_t rx_id;
    uint32_t tx_id;
    uint8_t disable_behavior; /* DM_MOTOR_ZERO_CURRENT or DM_MOTOR_HARDWARE_DISABLE
    DM_MOTOR_ZERO_CURRENT: set a zero current to the motor
    DM_MOTOR_HARDWARE_DISABLE: disable the motor by sending disable signal to motor driver
    
    */

    Motor_Reversal_t motor_reversal;
    float pos_offset;
    float gear_ratio;
    float kp;
    float kd;
} DM_Motor_Config_t;

typedef enum _DM_Motor_Type {
    DM_4310,
    DM_4340,
    DM_8009,
    DM_10010
} DM_Motor_Type_t;

typedef struct _DM_Motor {
    /* CAN Information */
    DM_Motor_Type_t motor_type;
    uint8_t can_bus;

    uint8_t control_mode;
    uint8_t enabled; // 0: disabled, 1: enabled
    uint8_t send_pending_flag; // bitwise flag, see @ref DM_MOTOR_SEND_PENDING and @ref DM_MOTOR_ENABLE_PENDING
    uint16_t tx_id;
    uint16_t rx_id;
    uint8_t disable_behavior;
    CAN_Instance_t *can_instance;
    
    /* Motor Target */
    float target_pos;
    float target_vel;
    float kp;
    float kd;
    float torq;

    /* Motor Sensor Feedback */
    DM_Motor_Stats_t *stats;
} DM_Motor_Handle_t;

void DM_Motor_Disable_Motor(DM_Motor_Handle_t *motor);
void DM_Motor_Enable_Motor(DM_Motor_Handle_t *motor);
DM_Motor_Handle_t* DM_Motor_Init(DM_Motor_Config_t *config, DM_Motor_Type_t motor_type);
// Queues a RAM register write for DM_Motor_Send(); does not confirm motor acceptance.
void DM_Motor_Set_Control_Mode(DM_Motor_Handle_t *motor, uint8_t control_mode);
void DM_Motor_Ctrl_MIT(DM_Motor_Handle_t *motor, float target_pos, float target_vel, float torq);
void DM_Motor_Ctrl_MIT_PD(DM_Motor_Handle_t *motor, float target_pos, float target_vel, float torq, float kp, float kd);
void DM_Motor_Set_MIT_PD(DM_Motor_Handle_t *motor, float kp, float kd);
// Joint position (rad) and nonnegative joint speed limit (rad/s), converted to motor coordinates.
// Select DM_MOTOR_POS_VEL before use; DM_Motor_Send() transmits the queued command.
void DM_Motor_CtrlPosVel(DM_Motor_Handle_t *motor, float target_pos, float target_vel);
void DM_Motor_CtrlVel(DM_Motor_Handle_t *motor, float target_vel);

/**
 * Global function to send the motor control data
*/
void DM_Motor_Send(void);

void DM_Motor_Disable_All(void);
#endif
