#ifndef _SERIAL_ARM_H_
#define _SERIAL_ARM_H_

#include <stdint.h>
#include <string.h>

typedef struct SerialArm_down
{
    int state;                // 0: 0123mode, 1: 456mode
    float joint0_or_reserved; // -pi ~ pi
    float joint14;
    float joint25;
    float joint36;
} SerialArm_down_t;

typedef struct SerialArm_down_formated
{
    int8_t state; // 0: 0123mode, 1: 456mode
    int8_t joint0_or_reserved;
    int16_t joint14;
    int16_t joint25;
    int16_t joint36;
} SerialArm_down_formated_t; // 8 bytes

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

typedef struct {
    float x, y, z;
    float roll, pitch, yaw;
} Pose;


typedef struct SerialArm_up_formated
{
    int8_t x;
    int8_t y;
    int8_t z;
    int8_t roll;
    int16_t pitch;
    int16_t yaw;
} SerialArm_up_formated_t; // 8 bytes

#define PI 3.14159265358979323846
#define INT8_MAX 0x7F
#define INT16_MAX 0x7FFF
#define CLIP_IN_RANGE(value, max) ((value) <= (-max) ? (-max) : ((value) >= (max) ? (max) : (value)))
#define CLIP_AND_MAP_TO_RANGE(value, old_max, new_max) \
    ((value) <= -(old_max) ? -(new_max) : ((value) >= (old_max) ? (new_max) : ((value) * (new_max) / (old_max))))

void SerialArm_down_encode(SerialArm_down_t input, SerialArm_down_formated_t data);

void SerialArm_down_decode(uint8_t* data_formated, SerialArm_down_t *output);
void SerialArm_up_encode(Pose input, SerialArm_up_formated_t* data);
void SerialArm_down_decode(uint8_t* data_formated, SerialArm_down_t *output);
void SerialArm_up_decode(SerialArm_up_formated_t data, Pose *output);

#endif
