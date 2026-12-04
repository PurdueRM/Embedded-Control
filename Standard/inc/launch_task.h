#ifndef LAUNCH_TASK_H
#define LAUNCH_TASK_H

#include "dji_motor.h"

// TODO. Copied from swerve

#define NUM_SHOTS 6
#define SHOT_ANGLE_OFFSET_RAD (2 * PI / NUM_SHOTS)
#define FEED_TOLERANCE (5 * PI / 180) // 5 degree tolerance 
<<<<<<< HEAD
#define FEED_RATE  (60.0 / NUM_SHOTS * 5.0) // 15 HZ
=======
#define FEED_RATE  (60.0 / NUM_SHOTS * 15.0) // 15 HZ
>>>>>>> 5bac0d30ed5c24d5a5e8e8711232ec7428d1f536

void Launch_Task_Init(void);
void Launch_Ctrl_Loop(void);
void handleSingleFire(void);
void startFlywheel(void);
void stopFlywheel(void);
void handleFullAuto(void);

/**
 * @brief Rejiggle the feed motor to prevent jams
 */
void rejiggle(void);

#endif // LAUNCH_TASK_H
