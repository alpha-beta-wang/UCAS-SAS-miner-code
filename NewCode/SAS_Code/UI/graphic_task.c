#include "graphic_task.h"
#include "referee.h"
#include "ui_interface.h"
#include "referee.h"
#include "robot_config.h"
#include "robot_total_mode_task.h"
#include  "shoot_task.h"

uint8_t test1 = 0;
/// @brief 三维ID,s，p表示编号，v表示分组
#define GET_ID(s,p,v) (((s)<<16)|((p)<<8)|((v)))//使用3个byte值构建图形ID

//分组ID
#define FRIC_GROUP_ID 0//摩擦轮状态
#define MODE_GROUP_ID 1//小陀螺模式显示
#define AIM_GROUP_ID 2//瞄准具，包括车道线，瞄准刻度线，自瞄状态
#define ATTACK_GROUP_ID 3//装甲板受打击状态
#define SUPER_CUP_GROUP_ID 4//超级电容状态

extern UART_HandleTypeDef huart6;

// /// @brief 图形发送数据缓冲区
// static graphic_data_struct_t graphic_buffer[GRAPHIC_BUFFER_SIZE];
// static uint16_t buffer_next_read = 0;//下一个读取位置
// static uint16_t buffer_next_write = 0;//下一个写入位置
// static uint16_t buffer_size = 0;//当前缓冲区已占用大小

// static graphic_data_struct_t data_trashed;//充当垃圾桶，当缓冲区满后，所有要写入的数据都会被写入到这里，不需要管它

// /// @brief 与裁判系统通信的数据
// static toREF_t toREF_data;

// /// @brief 字符串发送数据缓冲区
// static string_data_struct_t string_buffer[GRAPHIC_BUFFER_SIZE];
// static uint16_t string_buffer_next_read = 0;//下一个读取位置
// static uint16_t string_buffer_next_write = 0;//下一个写入位置
// static uint16_t string_buffer_size = 0;//当前缓冲区已占用大小

// static string_data_struct_t string_data_trashed;//充当垃圾桶，当缓冲区满后，所有要写入的数据都会被写入到这里，不需要管它

// /// @brief 与裁判系统通信的字符串数据
// static toREF_t_string toREF_data_string;

// /// @brief 从数据流中读取一个图形数据项
// /// @return 读取的图形数据项。如果没有可以读取的（缓冲区空），返回0
// graphic_data_struct_t* graphic_buffer_read()
// {
//     if (buffer_size == 0) {
//         return 0;
//     }
//     graphic_data_struct_t* re = &graphic_buffer[buffer_next_read];
//     buffer_next_read = (buffer_next_read + 1) % GRAPHIC_BUFFER_SIZE;
//     buffer_size -= 1;
//     return re;
// }

// /// @brief 向数据流中写入图形数据项
// /// @return 写入的数据。如果没有可以写入的（缓冲区满），返回垃圾桶
// graphic_data_struct_t* graphic_buffer_write()
// {
//     if (buffer_size == GRAPHIC_BUFFER_SIZE) {
//         return &data_trashed;
//     }
//     graphic_data_struct_t* re = &graphic_buffer[buffer_next_write];
//     buffer_next_write = (buffer_next_write + 1) % GRAPHIC_BUFFER_SIZE;
//     buffer_size += 1;
//     return re;
// }

// /// @brief 从数据流中读取一个字符串数据项
// /// @return 读取的字符串数据项。如果没有可以读取的（缓冲区空），返回0
// string_data_struct_t* string_buffer_read()
// {
//     if (string_buffer_size == 0) {
//         return 0;
//     }
//     string_data_struct_t* re = &string_buffer[string_buffer_next_read];
//     string_buffer_next_read = (string_buffer_next_read + 1) % GRAPHIC_BUFFER_SIZE;
//     string_buffer_size -= 1;
//     return re;
// }

// /// @brief 向数据流中写入字符串数据项
// /// @return 写入的字符串数据。如果没有可以写入的（缓冲区满），返回垃圾桶
// string_data_struct_t* string_buffer_write()
// {
//     if (string_buffer_size == GRAPHIC_BUFFER_SIZE) {
//         return &string_data_trashed;
//     }
//     string_data_struct_t* re = &string_buffer[buffer_next_write];
//     string_buffer_next_write = (string_buffer_next_write + 1) % GRAPHIC_BUFFER_SIZE;
//     string_buffer_size += 1;
//     return re;
// }

/// @brief 向数据流中写入图形数据项（测试函数
graphic_data_struct_t* graphic_buffer_write()
{
    graphic_data_struct_t re;
    return &re;
}

/// @brief 向数据流中写入字符串数据项(测试函数
string_data_struct_t* string_buffer_write()
{
    string_data_struct_t re;
    return &re;
}

/// @brief 超级电容显示值设定
// void graphic_set_super_cup(uint8_t val) {
//     super_cup_val_tmp = val;
// }

/// @brief 背景控件及相关状态初始化
void graphic_init()
{
    // graphic_set_super_cup(SUPER_CUP_FULL_CAP);//超电初始值设定

// //超级电容
//     graphic_draw_circle(graphic_data_set_inf(graphic_buffer_write(), GET_ID(0, 0, SUPER_CUP_GROUP_ID), 
//          Graphic_OP_Add, 0, Graphic_Color_Purple ), 10,(graphic_point) {GRAPHIC_SCREEN_WIDTH-1920+1681, 558}, 60);
//     graphic_draw_integer(graphic_data_set_inf(graphic_buffer_write(), GET_ID(0, 1, SUPER_CUP_GROUP_ID), 
//         Graphic_OP_Add, 0, Graphic_Color_Cyan ),18 ,1,  (graphic_point){1655, 579}, 100);

//瞄准具（参数待测量，需要更改的部分用0101暂时填充）
#ifdef INFANTRY
    //左车道线
    graphic_draw_line(graphic_data_set_inf(graphic_buffer_write(), GET_ID(0, 0, AIM_GROUP_ID), 
        Graphic_OP_Add, 0, Graphic_Color_Yellow ),2 , (graphic_point){0101 , 0101}, (graphic_point){0101 ,0101 });
    //右车道线
    graphic_draw_line(graphic_data_set_inf(graphic_buffer_write(), GET_ID(0, 1, AIM_GROUP_ID), 
        Graphic_OP_Add, 0, Graphic_Color_Yellow ),2 , (graphic_point){0101 ,0101 }, (graphic_point){0101 ,0101 });
    //中心线
    graphic_draw_line(graphic_data_set_inf(graphic_buffer_write(), GET_ID(0, 2, AIM_GROUP_ID), 
        Graphic_OP_Add, 0, Graphic_Color_Yellow ),2 , (graphic_point){960, 109}, (graphic_point){960, 454});
    //刻度线
    graphic_draw_line(graphic_data_set_inf(graphic_buffer_write(), GET_ID(0, 3, AIM_GROUP_ID), 
        Graphic_OP_Add, 0, Graphic_Color_Yellow ),2 , (graphic_point){932,0101 }, (graphic_point){988, 0101});//1m
    graphic_draw_line(graphic_data_set_inf(graphic_buffer_write(), GET_ID(0, 4, AIM_GROUP_ID), 
        Graphic_OP_Add, 0, Graphic_Color_Yellow ),2 , (graphic_point){932,0101 }, (graphic_point){988, 0101});
    graphic_draw_line(graphic_data_set_inf(graphic_buffer_write(), GET_ID(0, 5, AIM_GROUP_ID), 
        Graphic_OP_Add, 0, Graphic_Color_Yellow ),2 , (graphic_point){932,0101 }, (graphic_point){988, 0101});
    graphic_draw_line(graphic_data_set_inf(graphic_buffer_write(), GET_ID(0, 6, AIM_GROUP_ID), 
        Graphic_OP_Add, 0, Graphic_Color_Yellow ),2 , (graphic_point){932,0101 }, (graphic_point){988, 0101});
    graphic_draw_line(graphic_data_set_inf(graphic_buffer_write(), GET_ID(0, 7, AIM_GROUP_ID), 
        Graphic_OP_Add, 0, Graphic_Color_Yellow ),2 , (graphic_point){932, 0101}, (graphic_point){988, 0101});//9m
    graphic_draw_char(string_data_set_inf(string_buffer_write(), GET_ID(0, 8, AIM_GROUP_ID), 
        Graphic_OP_Add, 0, Graphic_Color_Yellow ),11 ,1,  (graphic_point){992, 0101}, "1m");//1m
    graphic_draw_char(string_data_set_inf(string_buffer_write(), GET_ID(0, 9, AIM_GROUP_ID), 
        Graphic_OP_Add, 0, Graphic_Color_Yellow ),11 ,1,  (graphic_point){992, 0101}, "3m");
    graphic_draw_char(string_data_set_inf(string_buffer_write(), GET_ID(0, 10, AIM_GROUP_ID), 
        Graphic_OP_Add, 0, Graphic_Color_Yellow ),11 ,1,  (graphic_point){992, 0101}, "5m");
    graphic_draw_char(string_data_set_inf(string_buffer_write(), GET_ID(0, 11, AIM_GROUP_ID), 
        Graphic_OP_Add, 0, Graphic_Color_Yellow ),11 ,1,  (graphic_point){992, 0101}, "7m");
    graphic_draw_char(string_data_set_inf(string_buffer_write(), GET_ID(0, 12, AIM_GROUP_ID), 
        Graphic_OP_Add, 0, Graphic_Color_Yellow ),11 ,1,  (graphic_point){992, 0101}, "9m");
#endif

#ifdef HERO
    //左车道线
    graphic_draw_line(graphic_data_set_inf(graphic_buffer_write(), GET_ID(0, 0, AIM_GROUP_ID), 
        Graphic_OP_Add, 0, Graphic_Color_Yellow ),2 , (graphic_point){0101 ,0101 }, (graphic_point){0101 ,0101 });
    //右车道线
    graphic_draw_line(graphic_data_set_inf(graphic_buffer_write(), GET_ID(0, 1, AIM_GROUP_ID), 
        Graphic_OP_Add, 0, Graphic_Color_Yellow ),2 , (graphic_point){ 0101,0101 }, (graphic_point){0101 ,0101 });
    //中心线
    graphic_draw_line(graphic_data_set_inf(graphic_buffer_write(), GET_ID(0, 2, AIM_GROUP_ID), 
        Graphic_OP_Add, 0, Graphic_Color_Yellow ),2 , (graphic_point){960, 109}, (graphic_point){960, 454});
    //刻度线
    graphic_draw_line(graphic_data_set_inf(graphic_buffer_write(), GET_ID(0, 3, AIM_GROUP_ID), 
        Graphic_OP_Add, 0, Graphic_Color_Yellow ),2 , (graphic_point){932,0101 }, (graphic_point){988,0101 });//1m
    graphic_draw_line(graphic_data_set_inf(graphic_buffer_write(), GET_ID(0, 4, AIM_GROUP_ID), 
        Graphic_OP_Add, 0, Graphic_Color_Yellow ),2 , (graphic_point){932,0101 }, (graphic_point){988,0101 });
    graphic_draw_line(graphic_data_set_inf(graphic_buffer_write(), GET_ID(0, 5, AIM_GROUP_ID), 
        Graphic_OP_Add, 0, Graphic_Color_Yellow ),2 , (graphic_point){932,0101 }, (graphic_point){988,0101 });
    graphic_draw_line(graphic_data_set_inf(graphic_buffer_write(), GET_ID(0, 6, AIM_GROUP_ID), 
        Graphic_OP_Add, 0, Graphic_Color_Yellow ),2 , (graphic_point){932,0101 }, (graphic_point){988,0101 });
    graphic_draw_line(graphic_data_set_inf(graphic_buffer_write(), GET_ID(0, 7, AIM_GROUP_ID), 
        Graphic_OP_Add, 0, Graphic_Color_Yellow ),2 , (graphic_point){932,0101 }, (graphic_point){988,0101 });//9m
    graphic_draw_char(string_data_set_inf(string_buffer_write(), GET_ID(0, 8, AIM_GROUP_ID), 
        Graphic_OP_Add, 0, Graphic_Color_Yellow ),15 ,1,  (graphic_point){992,0101 }, "1m");//1m
    graphic_draw_char(string_data_set_inf(string_buffer_write(), GET_ID(0, 9, AIM_GROUP_ID), 
        Graphic_OP_Add, 0, Graphic_Color_Yellow ),15 ,1,  (graphic_point){992,0101 }, "3m");
    graphic_draw_char(string_data_set_inf(string_buffer_write(), GET_ID(0, 10, AIM_GROUP_ID), 
        Graphic_OP_Add, 0, Graphic_Color_Yellow ),15 ,1,  (graphic_point){992,0101 }, "5m");
    graphic_draw_char(string_data_set_inf(string_buffer_write(), GET_ID(0, 11, AIM_GROUP_ID), 
        Graphic_OP_Add, 0, Graphic_Color_Yellow ),15 ,1,  (graphic_point){992,0101 }, "7m");
    graphic_draw_char(string_data_set_inf(string_buffer_write(), GET_ID(0, 12, AIM_GROUP_ID), 
        Graphic_OP_Add, 0, Graphic_Color_Yellow ),15 ,1,  (graphic_point){992,0101 }, "9m");
#endif

#ifndef MINER
//摩擦轮状态
    graphic_draw_char(string_data_set_inf(string_buffer_write(), GET_ID(0, 0, FRIC_GROUP_ID), 
        Graphic_OP_Add, 0, Graphic_Color_White ),18 ,1,  (graphic_point){47, 783}, "FRIC > ");
    graphic_draw_circle(graphic_data_set_inf(graphic_buffer_write(), GET_ID(0, 1, FRIC_GROUP_ID), 
         Graphic_OP_Add, 0, Graphic_Color_Orange ), 8,(graphic_point) {169, 665}, 12);

//自瞄状态
    graphic_draw_char(string_data_set_inf(string_buffer_write(), GET_ID(0, 13, AIM_GROUP_ID), 
        Graphic_OP_Add, 0, Graphic_Color_White ),18 ,1,  (graphic_point){47, 679}, "AIM > ");
    graphic_draw_circle(graphic_data_set_inf(graphic_buffer_write(), GET_ID(0, 14, AIM_GROUP_ID), 
         Graphic_OP_Add, 0, Graphic_Color_Orange ), 8,(graphic_point) {169, 766}, 12);

//小陀螺模式显示
    graphic_draw_char(string_data_set_inf(string_buffer_write(), GET_ID(0, 0, MODE_GROUP_ID), 
        Graphic_OP_Add, 0, Graphic_Color_Cyan ),18 ,1,  (graphic_point){47, 726}, "SPINNER > ");
    graphic_draw_circle(graphic_data_set_inf(graphic_buffer_write(), GET_ID(0, 1, MODE_GROUP_ID), 
         Graphic_OP_Add, 0, Graphic_Color_Orange ), 8,(graphic_point) {210, 712}, 12);

// //装甲板状态显示
//     graphic_draw_circle(graphic_data_set_inf(graphic_buffer_write(), GET_ID(0, 0, ATTACK_GROUP_ID), 
//          Graphic_OP_Add, 0, Graphic_Color_Orange ), 8,(graphic_point) {742, 839}, 12);//装甲板1
//     graphic_draw_circle(graphic_data_set_inf(graphic_buffer_write(), GET_ID(0, 1, ATTACK_GROUP_ID), 
//          Graphic_OP_Add, 0, Graphic_Color_Orange ), 8,(graphic_point) {833, 839}, 12);
//     graphic_draw_circle(graphic_data_set_inf(graphic_buffer_write(), GET_ID(0, 2, ATTACK_GROUP_ID), 
//          Graphic_OP_Add, 0, Graphic_Color_Orange ), 8,(graphic_point) {1036, 839}, 12);
//     graphic_draw_circle(graphic_data_set_inf(graphic_buffer_write(), GET_ID(0, 3, ATTACK_GROUP_ID), 
//          Graphic_OP_Add, 0, Graphic_Color_Orange ), 8,(graphic_point) {1173, 839}, 12);
#endif
}

/// @brief 动态控件状态更改，包括装甲板受打击状态显示，超级电容状态及离线检测，摩擦轮小陀螺状态更新
void graphic_move(){
#ifndef MINER
//装甲板受打击状态显示，受打击后对应圈变紫一段时间
    // static uint8_t Armor_time = 0;
    // if(!get_whether_armor_hurt()){//待调试，是否未受到打击时该值仍为0，若是则此处逻辑有问题
    //         Armor_time = 26;
    // }
    // if(Armor_time > 0)
    //     Armor_time --;
    // (get_hurt_armor_id() & 0x01) && Armor_time ?//ID 1
    // graphic_draw_circle(graphic_data_set_inf(graphic_buffer_write(), GET_ID(0, 0, ATTACK_GROUP_ID), 
    //      Graphic_OP_Change, 0, Graphic_Color_Purple ), 8,(graphic_point) {742, 839}, 12):
    // graphic_draw_circle(graphic_data_set_inf(graphic_buffer_write(), GET_ID(0, 0, ATTACK_GROUP_ID), 
    //      Graphic_OP_Change, 0, Graphic_Color_Orange ), 8,(graphic_point) {742, 839}, 12);
    
    // (get_hurt_armor_id() & 0x02) && Armor_time ?//ID 2
    // graphic_draw_circle(graphic_data_set_inf(graphic_buffer_write(), GET_ID(0, 1, ATTACK_GROUP_ID), 
    //      Graphic_OP_Change, 0, Graphic_Color_Purple ), 8,(graphic_point) {833, 839}, 12):
    // graphic_draw_circle(graphic_data_set_inf(graphic_buffer_write(), GET_ID(0, 1, ATTACK_GROUP_ID), 
    //      Graphic_OP_Change, 0, Graphic_Color_Orange ), 8,(graphic_point) {833, 839}, 12);

    // (get_hurt_armor_id() & 0x04) && Armor_time ?//ID 3
    // graphic_draw_circle(graphic_data_set_inf(graphic_buffer_write(), GET_ID(0, 2, ATTACK_GROUP_ID), 
    //      Graphic_OP_Change, 0, Graphic_Color_Purple ), 8,(graphic_point) {1036, 839}, 12):
    // graphic_draw_circle(graphic_data_set_inf(graphic_buffer_write(), GET_ID(0, 2, ATTACK_GROUP_ID), 
    //      Graphic_OP_Change, 0, Graphic_Color_Orange ), 8,(graphic_point) {1036, 839}, 12);

    // (get_hurt_armor_id() & 0x08) && Armor_time ?//ID 4
    // graphic_draw_circle(graphic_data_set_inf(graphic_buffer_write(), GET_ID(0, 3, ATTACK_GROUP_ID), 
    //      Graphic_OP_Change, 0, Graphic_Color_Purple ), 8,(graphic_point) {1173, 839}, 12):
    // graphic_draw_circle(graphic_data_set_inf(graphic_buffer_write(), GET_ID(0, 3, ATTACK_GROUP_ID), 
    //      Graphic_OP_Change, 0, Graphic_Color_Orange ), 8,(graphic_point) {1173, 839}, 12);
    test1 = 1;
//自瞄状态监测
    (robot_is_auxiliaryTarget() && 1) ?
    graphic_draw_circle(graphic_data_set_inf(graphic_buffer_write(), GET_ID(0, 14, AIM_GROUP_ID), 
         Graphic_OP_Add, 0, Graphic_Color_Purple ), 8,(graphic_point) {169, 766}, 12):
    graphic_draw_circle(graphic_data_set_inf(graphic_buffer_write(), GET_ID(0, 14, AIM_GROUP_ID), 
         Graphic_OP_Add, 0, Graphic_Color_Orange ), 8,(graphic_point) {169, 766}, 12);

//摩擦轮状态监测
    (ui_get_fric_state() && 1) ?
    graphic_draw_circle(graphic_data_set_inf(graphic_buffer_write(), GET_ID(0, 1, FRIC_GROUP_ID), 
         Graphic_OP_Change, 0, Graphic_Color_Green ), 8,(graphic_point) {169, 766}, 12):
    graphic_draw_circle(graphic_data_set_inf(graphic_buffer_write(), GET_ID(0, 1, FRIC_GROUP_ID), 
         Graphic_OP_Change, 0, Graphic_Color_Orange ), 8,(graphic_point) {169, 766}, 12);

//小陀螺状态监测
   (*(get_robot_present_mode()) == ROBOT_STATE_SPINNER) ?
    graphic_draw_circle(graphic_data_set_inf(graphic_buffer_write(), GET_ID(0, 1, MODE_GROUP_ID), 
         Graphic_OP_Change, 0, Graphic_Color_Green ), 8,(graphic_point) {210, 712}, 12):
    graphic_draw_circle(graphic_data_set_inf(graphic_buffer_write(), GET_ID(0, 1, MODE_GROUP_ID), 
         Graphic_OP_Change, 0, Graphic_Color_Orange ), 8,(graphic_point) {210, 712}, 12);

// //超级电容状态显示
//     graphic_draw_arc(graphic_data_set_inf(graphic_buffer_write(), GET_ID(0, 0, SUPER_CUP_GROUP_ID), 
//         Graphic_OP_Change, 1, Graphic_Color_Purple),
//         0, 360 * super_cup_val_tmp / 100, 10, (graphic_point) {GRAPHIC_SCREEN_WIDTH-1920+1681, 558}, (graphic_point) {60, 60});
//     graphic_draw_integer(graphic_data_set_inf(graphic_buffer_write(), GET_ID(0, 1, SUPER_CUP_GROUP_ID), 
//         Graphic_OP_Change, 0, Graphic_Color_Cyan ),18 ,1,  (graphic_point){1655, 579}, super_cup_val_tmp);
// }
#endif
}

/// @brief 向裁判系统发送图形数据
void send_to_referee(toREF_t * data)
{
    static uint8_t usart_tx_buf[sizeof(toREF_t)];
    memcpy(usart_tx_buf, (uint8_t*)data, sizeof(toREF_t));
    // usart6_tx_dma_enable(usart_tx_buf, sizeof(toREF_t));
    HAL_UART_Transmit(&huart6, (uint8_t*)&usart_tx_buf, sizeof(toREF_t), 999);
}

/// @brief 向裁判系统发送字符串数据
void send_to_referee_string(toREF_t_string * data){
    static uint8_t usart_tx_buf[sizeof(toREF_t_string)];
    memcpy(usart_tx_buf, (uint8_t*)data, sizeof(toREF_t_string));
    // usart6_tx_dma_enable(usart_tx_buf, sizeof(toREF_t_string));
    HAL_UART_Transmit(&huart6, (uint8_t*)&usart_tx_buf, sizeof(toREF_t_string), 999);
}

/// @brief 更新graphic_now_data
void graphic_data_update()
{
    //等待main中完成对MCU UART6的初始化
	vTaskDelay(200);
    graphic_init();
    while(1){
        /***********绘制更新*********/
        // graphic_set_super_cup(super_cup_val_tmp);
        graphic_move();
        /***************************/

        // uint16_t i = 0;
        // graphic_data_struct_t* g;
        // while (i < GRAPHIC_DATA_PERTIME && (g = graphic_buffer_read())) {
        //     toREF_data.grapic_data_struct[i] = *g;
        //     ++i;
        // }
        // while (i < GRAPHIC_DATA_PERTIME) {
        //     graphic_data_set_blank(&toREF_data.grapic_data_struct[i]);
        //     ++i;
        // }
        // ui_proc_7_frame(&toREF_data, get_robot_id());
        // send_to_referee(&toREF_data);
    }
}


