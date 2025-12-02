#ifndef SERIAL_ENCODER_H
#define SERIAL_ENCODER_H

#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C"
{
#endif

#define INT14_MAX (0x1FFF)
#define INT15_MAX (0x3FFF)
    /// @brief 指令结构体
    typedef struct NUC_can_cmd_decoded_t
    {
        float vx;  // -1 ~ 1
        float vy;  // -1 ~ 1
        float w;   // -1 ~ 1

        float pitch;    // -0.3 ~ 0.3
        float yaw;      // -1 ~ 1
        uint8_t shoot;  // 0 or 1
        uint8_t found;  // 0 or 1
    } NUC_can_cmd_decoded_t;

    /// @brief 用于转为字节数据的中间结构体
    typedef struct Encoded_datas
    {
        int8_t vx;
        int8_t vy;
        int8_t w;
        int8_t delta_pitch;
        // int16_t yawshoot;
        uint16_t shoot : 1;
        uint16_t found : 1;
        int16_t delta_yaw : 14;
    } Encoded_datas;

#define LIMIT_INSIDE(x, min, max) ((x) < (min) ? (min) : ((x) > (max) ? (max) : (x)))
#define MAP(x, in_min, in_max, out_min, out_max)                     \
    ((x - in_min) * (out_max - out_min) / (float)(in_max - in_min) + \
        out_min)  // 将一个数值从一个范围映射到另一个范围，输出是float，但是在赋值给edata的时候会经过强制类型转换变成int
    // #define PI 3.14159265358979323846f // 这个宏在这里没有用到所以注释掉了

    /// @brief 编码函数
    void encode_serial(NUC_can_cmd_decoded_t *input, uint8_t output[8]);

#define int8_t2float(x) ((float)x / 0x7F)
    /// @brief 解码函数
    void decode_serial(uint8_t datas[8], NUC_can_cmd_decoded_t *output);

#ifdef __cplusplus
}
#endif

#endif  // SERIAL_ENCODER_H
