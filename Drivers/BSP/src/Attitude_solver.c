//
// Created by ken on 25-9-10.
//

#include "Attitude_solver.h"

float r_last, p_last, y_last;
float dt = 0.005f;

void AttitudeSolverInit(void)
{
    r_last = p_last = y_last = 0;
}

void AttitudeUpdate(float* roll, float* pitch, float* yaw)
{
    int16_t AX, AY, AZ;
    int16_t GX, GY, GZ;

    IMUGetRawData(&AX, &AY, &AZ, &GX, &GY, &GZ);

    float ax = (float)(AX) * ACCEL_K;
    float ay = (float)(AY) * ACCEL_K;
    float az = (float)(AZ) * ACCEL_K;
    float gx = (float)(GX) * GYRO_K;
    float gy = (float)(GY) * GYRO_K;
    float gz = (float)(GZ) * GYRO_K;

    //使用加速度解算 roll 和 pitch
    float roll_a, pitch_a;
    roll_a = atanf(ay / az);
    pitch_a = -atanf(ax / sqrtf(ay * ay + az * az));

    //使用陀螺仪解算，用欧拉运动学方程得到 RPY 角度增量，旋转顺序为 ZYX
    float roll_g, pitch_g, yaw_g;
    float v_roll = gx + sinf(p_last) * sinf(r_last) / cosf(p_last) * gy + cosf(r_last) * sinf(p_last) / cosf(p_last) * gz;
    float v_pitch = cosf(r_last) - sinf(r_last) * gz;
    float v_yaw = sinf(r_last) / cosf(p_last) * gy + cosf(r_last) / cosf(p_last) * gz;

    roll_g = r_last + v_roll * dt;
    pitch_g = p_last + v_pitch * dt;
    yaw_g = y_last + v_yaw * dt;

    //滤波部分，先采用一阶互补滤波
    const float K = 0.4f;
    float roll_out = r_last + (roll_g - roll_a) * K;
    float pitch_out = p_last + (pitch_g - pitch_a) * K;
    float yaw_out = yaw_g;

    r_last = roll_out;
    p_last = pitch_out;
    y_last = yaw_out;

    *roll = roll_out;
    *pitch = pitch_out;
    *yaw = yaw_out;
}
