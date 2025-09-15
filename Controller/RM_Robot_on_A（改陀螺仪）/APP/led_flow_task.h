#ifndef LED_TRIGGER_TASK_H
#define LED_TRIGGER_TASK_H


#include <main.h>
void WS_Load(void);
void WS_WriteAll_RGB(uint8_t n_R, uint8_t n_G, uint8_t n_B);
void WS_CloseAll(void);
void reset_ws2812(void);
uint32_t WS281x_Color(uint8_t red, uint8_t green, uint8_t blue);
void WS281x_SetPixelColor(uint16_t n, uint32_t GRBColor);
void WS281x_SetPixelRGB(uint16_t n ,uint8_t red, uint8_t green, uint8_t blue);
void ws2812_show_A(int color,int light);
uint32_t Wheel(uint8_t WheelPos);


void test_mode(void);  //测试模式
void game_mode(void);   //比赛模式








#endif



