#ifndef TAU_G_H
#define TAU_G_H

#include <stdint.h>
#include <string.h>

#define INT8_MAX 127
#define INT16_MAX 32767

#define CLIP_AND_MAP_TO_RANGE(value, old_max, new_max) \
    ((value) <= -(old_max) ? -(new_max) : ((value) >= (old_max) ? (new_max) : ((value) * (new_max) / (old_max))))

#ifdef __cplusplus
extern "C" {
#endif

typedef struct SerialArm_joints_taug
{
    int state_taug;                 // 0: 1-3, 1: 4-6
    float joint0_or_reserved_taug;  // 固定填 0
    float joint14_taug;
    float joint25_taug;
    float joint36_taug;
} SerialArm_joints_taug;

typedef struct SerialArm_joints_taug_formated
{
    int8_t state_taug;               // 0: 1-3, 1: 4-6
    int8_t joint0_or_reserved_taug;  // 固定填 0
    int16_t joint14_taug;
    int16_t joint25_taug;
    int16_t joint36_taug;
} SerialArm_joints_taug_formated;  // 8 bytes

#define TAU_MAX 50.0f  // 单位: N*m

static inline int8_t map_tau_to_i8(float tau)
{
    return (int8_t)CLIP_AND_MAP_TO_RANGE(tau, TAU_MAX, INT8_MAX);
}

static inline int16_t map_tau_to_i16(float tau)
{
    return (int16_t)CLIP_AND_MAP_TO_RANGE(tau, TAU_MAX, INT16_MAX);
}

static inline float map_i8_to_tau(int8_t v)
{
    return ((float)v / (float)INT8_MAX) * TAU_MAX;
}

static inline float map_i16_to_tau(int16_t v)
{
    return ((float)v / (float)INT16_MAX) * TAU_MAX;
}

void SerialArm_joints_taug_encode(const SerialArm_joints_taug *input, int8_t *data_formated);
void SerialArm_joints_taug_decode(const int8_t *data_formated, SerialArm_joints_taug *output);

void tau_g_on_rx_frame(const uint8_t data[8]);
void tau_g_get(float out_tau[7]);  // out_tau[1..6]
int tau_g_is_available(void);
int tau_g_is_fresh(uint32_t timeout_ms);
void tau_g_clear_available(void);

#ifdef __cplusplus
}
#endif

#endif  // TAU_G_H
