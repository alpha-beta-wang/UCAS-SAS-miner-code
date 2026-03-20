#ifndef REFEREE_H
#define REFEREE_H

#include "main.h"

#include "protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    RED_HERO = 1,
    RED_ENGINEER = 2,
    RED_STANDARD_1 = 3,
    RED_STANDARD_2 = 4,
    RED_STANDARD_3 = 5,
    RED_AERIAL = 6,
    RED_SENTRY = 7,
    BLUE_HERO = 101,
    BLUE_ENGINEER = 102,
    BLUE_STANDARD_1 = 103,
    BLUE_STANDARD_2 = 104,
    BLUE_STANDARD_3 = 105,
    BLUE_AERIAL = 106,
    BLUE_SENTRY = 107,
} robot_id_t;

typedef enum {
    PROGRESS_UNSTART = 0,
    PROGRESS_PREPARE = 1,
    PROGRESS_SELFCHECK = 2,
    PROGRESS_5sCOUNTDOWN = 3,
    PROGRESS_BATTLE = 4,
    PROGRESS_CALCULATING = 5,
} game_progress_t;
typedef __packed struct  // 0001
{
    uint8_t game_type : 4;
    uint8_t game_progress : 4;
    uint16_t stage_remain_time;
    uint64_t SyncTimeStamp;
} ext_game_state_t;

typedef __packed struct  // 0002
{
    uint8_t winner;
} ext_game_result_t;

typedef __packed struct  // 0003
{
    uint16_t red_1_robot_HP;
    uint16_t red_2_robot_HP;
    uint16_t red_3_robot_HP;
    uint16_t red_4_robot_HP;
    uint16_t reserved_0003_1;
    uint16_t red_7_robot_HP;
    uint16_t red_outpost_HP;
    uint16_t red_base_HP;
    uint16_t blue_1_robot_HP;
    uint16_t blue_2_robot_HP;
    uint16_t blue_3_robot_HP;
    uint16_t blue_4_robot_HP;
    uint16_t reserved_0003_2;
    uint16_t blue_7_robot_HP;
    uint16_t blue_outpost_HP;
    uint16_t blue_base_HP;
} ext_game_robot_HP_t;

typedef __packed struct  // 0101
{
    uint32_t event_type;
} ext_event_data_t;

typedef __packed struct  // 0104
{
    uint8_t level;
    uint8_t offending_robot_id;
    uint8_t count;
} ext_referee_warning_t;

typedef __packed struct  // 0x0201
{
    uint8_t robot_id;
    uint8_t robot_level;
    uint16_t current_HP;
    uint16_t maximum_HP;
    uint16_t shooter_barrel_cooling_value;
    uint16_t shooter_barrel_heat_limit;
    uint16_t chassis_power_limit;
    uint8_t power_management_gimbal_output : 1;
    uint8_t power_management_chassis_output : 1;
    uint8_t power_management_shooter_output : 1;
} ext_game_robot_state_t;

typedef __packed struct  // 0x0202
{
    uint16_t reserved_0202_1;
    uint16_t reserved_0202_2;
    float reserved;
    uint16_t buffer_energy;
    uint16_t shooter_17mm_1_barrel_heat;
    uint16_t shooter_17mm_2_barrel_heat;
    uint16_t shooter_42mm_barrel_heat;
} ext_power_heat_data_t;

typedef __packed struct  // 0x0203
{
    float x;
    float y;
    float angle;
} ext_game_robot_pos_t;

typedef __packed struct  // 0x0204
{
    uint8_t recovery_buff;
    uint8_t cooling_buff;
    uint8_t defence_buff;
    uint8_t vulnerability_buff;
    uint16_t attack_buff;
    uint8_t remaining_energy;
} ext_buff_musk_t;

typedef __packed struct  // 0x0206
{
    uint8_t armor_type : 4;
    uint8_t HP_deduction_reason : 4;
} ext_robot_hurt_t;

typedef __packed struct  // 0x0207
{
    uint8_t bullet_type;
    uint8_t bullet_num;
    uint8_t bullet_freq;
    float bullet_speed;
} ext_shoot_data_t;
typedef __packed struct
{
    uint16_t projectile_allowance_17mm;
    uint16_t projectile_allowance_42mm;
    uint8_t bullet_remaining_num;
} ext_bullet_remaining_t;
typedef __packed struct  // 0x0208
{
    uint32_t rfid_status;
} ex_rfid_status_t;
typedef __packed struct  // 0x0301
{
    uint16_t send_ID;
    uint16_t receiver_ID;
    uint16_t data_cmd_id;
    uint8_t *data;
} ext_student_interactive_data_t;

typedef __packed struct
{
    float data1;
    float data2;
    float data3;
    uint8_t data4;
} custom_data_t;

typedef __packed struct  // 0x302
{
    uint8_t data[30];  // 该值可设置，取决于自定义控制器
} custom_robot_data_t;

typedef __packed struct
{
    uint8_t data[64];
} ext_up_stream_data_t;

typedef __packed struct
{
    uint8_t data[32];
} ext_download_stream_data_t;

typedef __packed struct // 官方遥控器 & 键鼠控制
{
    uint16_t ch[4];
    uint8_t switch_position;
    uint8_t pause_button_down;
    uint8_t custom_button_left_down;
    uint8_t custom_button_right_down;
    uint8_t trigger_button_down;
    uint16_t dial_value;
    int16_t mouse_x;
    int16_t mouse_y;
    int16_t mouse_z;
    uint8_t left_button_down;
    uint8_t right_button_down;
    uint8_t mouse_middle_button_down;
    uint16_t keyboard_value;
} remote_control_t;

extern void init_referee_struct_data(void);
extern void referee_data_solve(uint8_t *frame);
int game_not_started(void);
void get_power_limit(uint16_t *powerLimit);
extern void get_chassis_power_and_buffer(fp32 *power, fp32 *buffer);
const remote_control_t *get_usart_remote_control_p(void);
uint8_t get_robot_id(void);
// #ifdef SENTRY_CHASSIS
uint16_t get_shoot_heat_limit(void);
uint16_t get_shoot_heat_1(void);
// uint16_t get_power_LIMITE(void);
// uint16_t get_power(void);
// uint16_t get_buff(void);
// #endif
// extern uint8_t get_hurt_armor_id(void);
// extern uint8_t get_whether_armor_hurt(void);

#ifdef USE_CAN
void get_toNUCData(uint8_t *sendToNuc);
#endif

#ifdef __cplusplus
}
#endif

#endif  // REFEREE_H
