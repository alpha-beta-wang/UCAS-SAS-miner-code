#ifndef SERIAL_TEST_UI_INTERFACE_H
#define SERIAL_TEST_UI_INTERFACE_H
#include"struct_typedef.h"
#include <string.h>
typedef struct
{
    uint8_t graphic_name[3];
    uint32_t operate_tpye : 3;
    uint32_t graphic_tpye : 3;
    uint32_t layer : 4;
    uint32_t color : 4;
    uint32_t start_angle : 9;//实际上为手册中的details_a，为了易读性命名为此，在整型数图形中不意味着起始角度
    uint32_t end_angle : 9;//details_b
    uint32_t width : 10;
    uint32_t start_x : 11;
    uint32_t start_y : 11;
    uint32_t radius : 10;//details_c
    uint32_t end_x : 11;//details_d
    uint32_t end_y : 11;//details_e
} graphic_data_struct_t;

typedef struct {
    uint8_t graphic_name[3];
    uint32_t operate_tpye: 3;
    uint32_t graphic_tpye: 3;
    uint32_t layer: 4;
    uint32_t color: 4;
    uint32_t font_size: 9;
    uint32_t str_length: 9;
    uint32_t width: 10;
    uint32_t start_x: 11;
    uint32_t start_y: 11;
    char string[30];
} string_data_struct_t;

// typedef struct {
//     uint8_t graphic_name[3];
//     uint32_t operate_tpyel: 3;
//     uint32_t graphic_tpye: 3;
//     uint32_t layer: 4;
//     uint32_t color: 4;
//     uint32_t font_size: 9;
//     uint32_t _b: 9;
//     uint32_t width: 10;
//     uint32_t start_x: 11;
//     uint32_t start_y: 11;
//     int32_t number;
// } number_data_struct_t;

typedef struct
{
    uint8_t SOF;//start of frame帧起始
    uint16_t length;
    uint8_t seq, crc8;
    uint16_t cmd_id, sub_id;
    uint16_t send_id, recv_id;
    // graphic_data_struct_t grapic_data_struct[1];
    uint8_t graphic_data[sizeof(graphic_data_struct_t)];
    uint16_t crc16;
} toREF_t;

typedef struct
{
    uint8_t SOF;//start of frame帧起始
    uint16_t length;
    uint8_t seq, crc8;
    uint16_t cmd_id, sub_id;
    uint16_t send_id, recv_id;
    // string_data_struct_t string_data_struct[1];
    uint8_t string_data[sizeof(string_data_struct_t)];
    uint16_t crc16;
} toREF_t_string;

// typedef struct {
//     uint8_t SOF;
//     uint16_t length;
//     uint8_t seq, crc8;
//     uint16_t cmd_id, sub_id;
//     uint16_t send_id, recv_id;
//     string_data_struct_t option;
//     uint16_t crc16;
// } ui_string_toREF_t;

extern void ui_proc_7_frame(toREF_t *msg, uint16_t self_id);
extern void ui_proc_1_frame(toREF_t *msg, uint16_t self_id);
extern void ui_proc_string_frame(toREF_t_string *msg, uint16_t self_id);
#endif //SERIAL_TEST_UI_INTERFACE_H
