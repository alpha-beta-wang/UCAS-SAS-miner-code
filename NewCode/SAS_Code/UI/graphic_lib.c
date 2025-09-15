#include"graphic_lib.h"

// /// @brief 与裁判系统通信的数据
// static toREF_t toREF_data;
// /// @brief 与裁判系统通信的字符串数据
// static toREF_t_string toREF_data_string;

/// @brief 图形数据发送函数
/// @param data 
void send_1_data(graphic_data_struct_t* data) {
    static toREF_t toREF_data;
    ui_proc_1_frame(&toREF_data, get_robot_id());
    // for(int8_t i = 0; i < 3; i++)
    //     toREF_data.grapic_data_struct[i].graphic_name[i] = data->graphic_name[i];
    // toREF_data.grapic_data_struct[0].operate_tpye = data->operate_tpye;
    // toREF_data.grapic_data_struct[0].graphic_tpye = data->graphic_tpye;
    // toREF_data.grapic_data_struct[0].layer = data->layer;
    // toREF_data.grapic_data_struct[0].color = data->color;
    // toREF_data.grapic_data_struct[0].start_angle = data->start_angle;
    // toREF_data.grapic_data_struct[0].end_angle = data->end_angle;    
    // toREF_data.grapic_data_struct[0].width = data->width;
    // toREF_data.grapic_data_struct[0].start_x = data->start_x;
    // toREF_data.grapic_data_struct[0].start_y = data->start_y;
    // toREF_data.grapic_data_struct[0].radius = data->radius;
    // toREF_data.grapic_data_struct[0].end_x = data->end_x;
    // toREF_data.grapic_data_struct[0].end_y = data->end_y;
    memcpy(toREF_data.graphic_data, (uint8_t*)data, sizeof(graphic_data_struct_t));
    send_to_referee(&toREF_data);
}

/// @brief 字符串数据发送函数
/// @param data 
void send_1_string_data(string_data_struct_t* data) {
    static toREF_t_string toREF_data;
    ui_proc_string_frame(&toREF_data, get_robot_id());
    // for(int8_t i = 0; i < 3; i++)
    //     toREF_data.string_data_struct[i].graphic_name[i] = data->graphic_name[i];
    // toREF_data.string_data_struct[0].operate_tpye = data->operate_tpye;
    // toREF_data.string_data_struct[0].font_size = data->font_size;
    // // toREF_data.string_data_struct[0].str_length = data->str_length;
    // toREF_data.string_data_struct[0].width = data->width;
    // toREF_data.string_data_struct[0].start_x = data->start_x;
    // toREF_data.string_data_struct[0].start_y = data->start_y;
    // strcpy(toREF_data.string_data_struct[0].string, data->string);
    memcpy(toREF_data.string_data, (uint8_t*)data, sizeof(string_data_struct_t));
    send_to_referee_string(&toREF_data);
}

void graphic_draw_line(graphic_data_struct_t* data, uint32_t width, const graphic_point start_point, const graphic_point end_point) {
    data->graphic_tpye=0;
    data->width = width;
    data->start_x = start_point.x;
    data->start_y = start_point.y;
    data->end_x = end_point.x;
    data->end_y = end_point.y;
    // return data;
    send_1_data(data);
    osDelay(setDelayTime);
}
void graphic_draw_rect(graphic_data_struct_t* data, uint32_t width, const graphic_point start_point, const graphic_point end_point) {
    data->graphic_tpye=1;
    data->width = width;
    data->start_x = start_point.x;
    data->start_y = start_point.y;
    data->end_x = end_point.x;
    data->end_y = end_point.y;
    // return data;
    send_1_data(data);
    osDelay(setDelayTime);
}
void graphic_draw_circle(graphic_data_struct_t* data, uint32_t width, const graphic_point centre_point, uint32_t radius) {
    data->graphic_tpye=2;
    data->width = width;
    data->start_x = centre_point.x;
    data->start_y = centre_point.y;
    data->radius = radius;
    // return data;
    send_1_data(data);
    osDelay(setDelayTime);
}

void graphic_draw_ellipse(graphic_data_struct_t* data, uint32_t width, const graphic_point centre_point, const graphic_point semi_axis) {
    data->graphic_tpye=3;
    data->width = width;
    data->start_x = centre_point.x;
    data->start_y = centre_point.y;
    data->end_x = semi_axis.x;
    data->end_y = semi_axis.y;
    // return data;
    send_1_data(data);
    osDelay(setDelayTime);
}
void graphic_draw_arc(graphic_data_struct_t* data, uint32_t start_angle, uint32_t end_angle, uint32_t width, const graphic_point centre_point, const graphic_point semi_axis) {
    data->graphic_tpye=4;
    data->width = width;
    data->start_angle = start_angle;
    data->end_angle = end_angle;
    data->start_x = centre_point.x;
    data->start_y = centre_point.y;
    data->end_x = semi_axis.x;
    data->end_y = semi_axis.y;
    send_1_data(data);
    osDelay(setDelayTime);
}
void graphic_draw_float(graphic_data_struct_t* data, uint32_t size, uint32_t precision, uint32_t width, const graphic_point start_point, fp32 number) {
    data->graphic_tpye=5;
    data->start_angle = size;
    data->end_angle = precision;
    data->start_x = start_point.x;
    data->start_y = start_point.y;
    data->width = width;
    data->radius = (int32_t)(number * 1000.0f);
    // return data;
    send_1_data(data);
    osDelay(setDelayTime);
}

void graphic_draw_integer(graphic_data_struct_t* data, uint32_t size, uint32_t width, const graphic_point start_point, int32_t number) {
    data->graphic_tpye=6;
    data->start_angle = size;//实际上为details_a
    data->start_x = start_point.x;
    data->start_y = start_point.y;
    data->width = width;
    data->radius = (uint32_t)(number>>22);
    data->end_x = (uint32_t)((number>>11) & 0x7ff);
    data->end_y = (uint32_t)(number & 0x7ff);
    // return data;
    send_1_data(data);
    osDelay(setDelayTime);
}

void graphic_draw_char(string_data_struct_t* data, uint32_t size, uint32_t width, const graphic_point start_point, char *string) {
    data->graphic_tpye=7;
    data->font_size = size;
    data->start_x = start_point.x;
    data->start_y = start_point.y;
    data->width = width;
    data->str_length = strlen(string);
    strcpy(data->string, string);
    // return data;
    send_1_string_data(data);
    osDelay(setDelayTime);
}

graphic_data_struct_t* graphic_data_set_inf(graphic_data_struct_t* data, uint32_t id, Graphic_OP op, uint32_t layer, Graphic_Color color) {
    uint32_t* ptr = (uint32_t*)(&data->graphic_name[0]);
    *ptr = id;
    data->operate_tpye = op;
    data->layer = layer;
    data->color = color;
    return data;
}

string_data_struct_t* string_data_set_inf(string_data_struct_t* data, uint32_t id, Graphic_OP op, uint32_t layer, Graphic_Color color) {
    uint32_t* ptr = (uint32_t*)(&data->graphic_name[0]);
    *ptr = id;
    data->operate_tpye = op;
    data->layer = layer;
    data->color = color;
    return data;
}

graphic_data_struct_t* graphic_data_set_blank(graphic_data_struct_t* data){
    data->operate_tpye=Graphic_OP_Blank;
}
