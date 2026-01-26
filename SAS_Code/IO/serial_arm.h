#ifndef SERIAL_ARM_H
#define SERIAL_ARM_H

#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C"
{
#endif

    /**
     * @brief 机械臂解算 接收通信解码后的控制信息
     */
    typedef struct SerialArm_down
    {
        int state;                 ///< 状态标志。0: 对应关节1,2,3; 1: 对应关节4,5,6
        float joint0_or_reserved;  ///< 关节0 角度或保留字段，范围 -pi 到 pi
        float joint14;             ///< 关节 1 或 4 的角度
        float joint25;             ///< 关节 2 或 5 的角度
        float joint36;             ///< 关节 3 或 6 的角度
    } SerialArm_down_t;

    /**
     * @brief 机械臂解算 NUC to C板串口通信数据结构
     * @details 用于实际串口传输
     *          浮点数传输时被映射转换为整数
     */
    typedef struct SerialArm_down_formated
    {
        int8_t state;               ///< 状态标志。0: 对应关节1,2,3; 1: 对应关节4,5,6
        int8_t joint0_or_reserved;  ///< 关节 0 角度或保留字段
        int16_t joint14;            ///< 关节 1 或 4 角度
        int16_t joint25;            ///< 关节 2 或 5 角度
        int16_t joint36;            ///< 关节 3 或 6 角度
    } SerialArm_down_formated_t;

    // #######################################

    // typedef struct SerialArm_up
    // {
    //     float x;     // -500 ~ 500 （mm）
    //     float y;     // -500 ~ 500 （mm）
    //     float z;     // -500 ~ 500 （mm）
    //     float roll;  // -pi ~ pi
    //     float pitch; // -pi ~ pi
    //     float yaw;   // -pi ~ pi
    // } Pose;

    /**
     * @brief 机械臂解算  吸盘位姿
     */
    typedef struct
    {
        float x, y, z;
        float roll, pitch, yaw;
    } Pose;

    /**
     * @brief 机械臂解算 C板 to NUC串口通信数据结构
     * @details  `Pose` 结构体编码后版本
     *          浮点数被映射转换为整数
     */
    typedef struct SerialArm_up_formated
    {
        int8_t x;       ///< 末端 x 坐标 (整数形式)
        int8_t y;       ///< 末端 y 坐标 (整数形式)
        int8_t z;       ///< 末端 z 坐标 (整数形式)
        int8_t roll;    ///< 末端 roll
        int16_t pitch;  ///< 末端 pitch
        int16_t yaw;    ///< 末端 yaw
    } SerialArm_up_formated_t;

#define PI 3.14159265358979323846
#define INT8_MAX 0x7F
#define INT16_MAX 0x7FFF
#define CLIP_IN_RANGE(value, max) \
    ((value) <= (-max) ? (-max) : ((value) >= (max) ? (max) : (value)))
#define CLIP_AND_MAP_TO_RANGE(value, old_max, new_max) \
    ((value) <= -(old_max)                             \
            ? -(new_max)                               \
            : ((value) >= (old_max) ? (new_max) : ((value) * (new_max) / (old_max))))

    void SerialArm_down_encode(SerialArm_down_t input, SerialArm_down_formated_t data);

    void SerialArm_down_decode(uint8_t *data_formated, SerialArm_down_t *output);
    void SerialArm_up_encode(Pose input, SerialArm_up_formated_t *data);
    void SerialArm_down_decode(uint8_t *data_formated, SerialArm_down_t *output);
    void SerialArm_up_decode(SerialArm_up_formated_t data, Pose *output);

#ifdef __cplusplus
}
#endif

#endif  // SERIAL_ARM_H