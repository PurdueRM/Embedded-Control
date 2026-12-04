#include "gimbal_task.h"

#include "robot.h"
#include "remote.h"
#include "user_math.h"
#include "dji_motor.h"
#include "imu_task.h"
#include "jetson_orin.h"
#include "dm_motor.h"

extern Robot_State_t g_robot_state;\
extern Remote_t g_remote;
extern IMU_t g_imu;
DM_Motor_Handle_t *g_yaw;
DM_Motor_Handle_t *g_pitch;
PID_t gimbal_imu_pid = {
    .kp = 10.0f,
    .ki = 0.0f,
    .kd = 1000.0f,
    .integral_limit = 0.0f,
    .output_limit = 3.0f
};
float tmp_yaw_angle_diff = 0.0f;
float g_yaw_torque = 0.0f;
float value = 0.0f;

float gimbal_target_vel = 0;
float gimbal_target_torque = 0;


void Gimbal_Task_Init(){
    DM_Motor_Config_t yaw_motor_config = {
        .can_bus = 1,
        .control_mode = DM_MOTOR_MIT,
        .pos_offset = 3.14,
        .rx_id = 0x11,
        .tx_id = 0x01,
        .disable_behavior = DM_MOTOR_ZERO_CURRENT,
        .motor_reversal = CCW_POS,
        .kp = 10.0f,
        .kd = 1.0f,
        // .gear_ratio = 1.098f,
        .gear_ratio = 2.0f,
    };

    DM_Motor_Config_t pitch_motor_config = {
        .can_bus = 2,
        .control_mode = DM_MOTOR_MIT,
        .rx_id = 0x12,
        .tx_id = 0x02,
        .pos_offset = -2.576,
        .disable_behavior = DM_MOTOR_ZERO_CURRENT,
        .motor_reversal = CCW_POS,
        .kp = 10.0f,
        .kd = 1.0f,
        .gear_ratio = 1.0f,
    };

    g_yaw = DM_Motor_Init(&yaw_motor_config, DM_4340);
    // DM_Motor_Set_Control_Mode(g_yaw, DM_MOTOR_VEL);
    DM_Motor_Set_Control_Mode(g_yaw, DM_MOTOR_MIT);
    // DM_Motor_Set_Control_Mode(g_yaw, DM_MOTOR_POS_VEL);
    g_pitch = DM_Motor_Init(&pitch_motor_config, DM_4310);
    DM_Motor_Set_Control_Mode(g_pitch, DM_MOTOR_MIT);
    DM_Motor_Enable_Motor(g_pitch);
}

void Gimbal_Ctrl_Loop() {
    gimbal_target_vel = g_remote.controller.left_stick.y / 600.0f * PI;
    DM_Motor_Enable_Motor(g_yaw);
    // DM_Motor_CtrlVel(g_yaw, gimbal_target_vel);
    // DM_Motor_CtrlPosVel(g_yaw, gimbal_target_vel, PI);
    DM_Motor_Ctrl_MIT(g_yaw, gimbal_target_vel, 0, 0);

    // if (g_yaw->stats->position_initialized == 1 && g_yaw->stats->pos_init_prev == 0) {
    //     g_yaw->stats->pos_offset = g_yaw->stats->pos_raw * -1;
    //     g_yaw->stats->pos_init_prev = 1;
    // }

    // // Control loop for gimbal
    // g_robot_state.gimbal.yaw_angle += g_remote.controller.right_stick.x/660.0f * 0.01f +  g_remote.mouse.x / 100000.0f;

    // // //Gimbal follow imu PID
    // tmp_yaw_angle_diff = (2*PI - g_robot_state.gimbal.yaw_angle) - (g_imu.rad.yaw - 0.0f);  //1.07f
    // __MAP_ANGLE_TO_UNIT_CIRCLE(tmp_yaw_angle_diff);
    // g_yaw_torque = PID(&gimbal_imu_pid, tmp_yaw_angle_diff);
    // __MAX_LIMIT(g_yaw_torque, -6.0f, 6.0f)

    // DM_Motor_Enable_Motor(g_yaw);
    // DM_Motor_Ctrl_MIT_PD(g_yaw, 0.0f, 0.0f, g_yaw_torque, 0.0f, 0.0f);
    // // gimbal_target_vel = g_remote.controller.right_stick.y/660.0f * 4 * PI;
    // // gimbal_target_torque = g_remote.controller.right_stick.y/660.0f * 10.0f;

    // // DM_Motor_Enable_Motor(g_yaw);
    // // DM_Motor_Ctrl_MIT_PD(g_yaw, 0.0f, gimbal_target_vel, 0.0f, 1.0f, 0.0f);
    // // DM_Motor_CtrlVel(g_yaw, gimbal_target_vel);

    // g_robot_state.gimbal.pitch_angle -= g_remote.controller.right_stick.y / 660.0f * 0.01f - g_remote.mouse.y/100000.0f;
    // __MAX_LIMIT(g_robot_state.gimbal.pitch_angle, -0.45f, 0.4f);
    
    // DM_Motor_Enable_Motor(g_pitch);
    // DM_Motor_Ctrl_MIT_PD(g_pitch, g_robot_state.gimbal.pitch_angle, 0.0f, 0.0f, 20.0f, 8.5f);
}