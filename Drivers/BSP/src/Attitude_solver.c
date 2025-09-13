//
// Created by ken on 25-9-10.
//

#include "Attitude_solver.h"

//原始数据
int16_t AX, AY, AZ;
int16_t GX, GY, GZ;

//姿态
uint8_t cali_past = 0;
uint16_t cali_time = 500;
float offset_yaw_k = 0.0f;
float offset_AX = 0;
float offset_AY = 0;
float offset_AZ = 0;

float r_last, p_last, y_last;
float roll_out, pitch_out, yaw_out;

//位置
float x = 0;
float y = 0;
float z = 0;

//矫正加速度偏置后的加速度，单位是 m/s2
float ax, ay, az;

float v_w_x = 0;
float v_w_y = 0;
float v_w_z = 0;

void AttitudeSolverInit(void)
{
    r_last = p_last = y_last = 0;
}

//校准 yaw 轴漂移
uint8_t Calibrate(float dt)
{
    if (cali_past)
        return 1;

    static uint16_t cali_cnt = 0;
    static int64_t AX_sum = 0;
    static int64_t AY_sum = 0;
    static int64_t AZ_sum = 0;

    if (cali_cnt < cali_time)
    {
        int16_t AX, AY, AZ;
        int16_t GX, GY, GZ;

        IMUGetRawData(&AX, &AY, &AZ, &GX, &GY, &GZ);

        AX_sum += AX;
        AY_sum += AY;
        AZ_sum += AZ;

        float gy = (float)(GY) * GYRO_K;
        float gz = (float)(GZ) * GYRO_K;

        float v_yaw = sinf(r_last) / cosf(p_last) * gy + cosf(r_last) / cosf(p_last) * gz;
        v_yaw *= 3.1415926f / 180.0f;
        float yaw_g = y_last + v_yaw * dt;
        y_last = yaw_g;

        cali_cnt++;
        return 0;
    }else
    {
        //yaw 漂移偏置
        offset_yaw_k = y_last / (cali_time * dt);
        cali_past = 1;

        //TODO：校准加速度偏移量
        offset_AX = AX_sum / cali_cnt;
        offset_AY = AY_sum / cali_cnt;
        offset_AZ = AZ_sum / cali_cnt - 16384;

        //归零
        AttitudeSolverInit();
        return 1;
    }
}

void AttitudeUpdate(float* roll, float* pitch, float* yaw, float dt)
{
    IMUGetRawData(&AX, &AY, &AZ, &GX, &GY, &GZ);

    ax = ((float)(AX) - offset_AX) * ACCEL_K;
    ay = ((float)(AY) - offset_AY) * ACCEL_K;
    az = ((float)(AZ) - offset_AZ) * ACCEL_K;
    float gx = (float)(GX) * GYRO_K;
    float gy = (float)(GY) * GYRO_K;
    float gz = (float)(GZ) * GYRO_K;

    //使用加速度解算 roll 和 pitch
    float roll_a, pitch_a;
    roll_a = atan2f(ay, az);
    pitch_a = -atan2f(ax, sqrtf(ay * ay + az * az));

    //使用陀螺仪解算，用欧拉运动学方程得到 RPY 角度增量，旋转顺序为 ZYX
    float roll_g, pitch_g, yaw_g;
    float v_roll = gx + tanf(p_last) * sinf(r_last) * gy + cosf(r_last) * tanf(p_last) * gz;
    float v_pitch = cosf(r_last) * gy - sinf(r_last) * gz;
    float v_yaw = sinf(r_last) / cosf(p_last) * gy + cosf(r_last) / cosf(p_last) * gz;

    v_roll *= 3.1415926f / 180.0f;
    v_pitch *= 3.1415926f / 180.0f;
    v_yaw *= 3.1415926f / 180.0f;

    roll_g = r_last + v_roll * dt;
    pitch_g = p_last + v_pitch * dt;
    yaw_g = y_last + v_yaw * dt - offset_yaw_k * dt;

    //滤波部分，先采用一阶互补滤波
    const float K = 0.98f;
    roll_out = roll_a + (roll_g - roll_a) * K;
    pitch_out = pitch_a + (pitch_g - pitch_a) * K;
    yaw_out = yaw_g;

    r_last = roll_out;
    p_last = pitch_out;
    y_last = yaw_out;

    *roll = roll_out;
    *pitch = pitch_out;
    *yaw = yaw_out;
}

void lowPassFilter(float* input, float* output, float dt)
{

}

void PositionUpdate(float roll, float pitch, float yaw, float dt)
{
    //加速度低通滤波

    //利用姿态还原大地系下的加速度
    float cr = cosf(roll);
    float sr = sinf(roll);
    float cp = cosf(pitch);
    float sp = sinf(pitch);
    float cy = cosf(yaw);
    float sy = sinf(yaw);

    float a_w_x = cp * cy * ax +
                 (cy * sp * sr - cr * sy) * ay +
                 (sr * sy + cr * cy * sp) * az;

    float a_w_y = sy * cp * ax +
             (sy * sp * sr + cy * cr) * ay +
             (sy * sp * cr - cy * sr) * az;

    float a_w_z = -sp * ax +
                   cp * sr * ay +
                   cp * cr * az;

    //减去重力
    a_w_z -= 9.81f;

    //合理的数值积分
    v_w_x += a_w_x * dt;
    v_w_y += a_w_y * dt;
    v_w_z += a_w_z * dt;

    x += v_w_x * dt;
    y += v_w_y * dt;
    z += v_w_z * dt;
}