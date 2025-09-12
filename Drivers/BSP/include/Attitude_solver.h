//
// Created by ken on 25-9-10.
//

#ifndef ATTITUDE_SOLVER_H
#define ATTITUDE_SOLVER_H

//std
#include <math.h>

//project
#include "MPU6050.h"

#define ACCEL_K 0.000061035f
#define GYRO_K 0.007629395f

//接口解耦
#define IMUGetRawData(ax, ay, az, gx, gy, gz) \
  MPU6050_GetData((ax), (ay), (az), (gx), (gy), (gz))

void AttitudeSolverInit(void);
uint8_t Calibrate(float dt);
void AttitudeUpdate(float* roll, float* pitch, float* yaw, float dt);

#endif //ATTITUDE_SOLVER_H
