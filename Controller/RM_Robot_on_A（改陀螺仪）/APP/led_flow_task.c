#include "led_flow_task.h"
#include "cmsis_os.h"
#include "main.h"
#include "tim.h"
#include "stm32f4xx_it.h"
#include "bsp_can.h"
#define PIXEL_NUM 8
#define NUM (24*PIXEL_NUM + 120)        // Reset 80us 
#define WS1 140
#define WS0 70

uint16_t send_Buf[NUM];

/*
*  0
* blue 1
* green 2
* blue_down 3
* red 4
* pink 5
* yellow 6
* white 7
*
*/
extern int key1;
extern int key2;
extern int key3;
extern int key4;
extern int key5;
extern int key6;
extern int key7;
extern Gyro_measure_t XYZ;
extern int wheel_num;   //锟斤拷锟斤拷
void led_RGB_flow_task(void const * argument)
{
	HAL_GPIO_WritePin(LED_RED_GPIO_Port,LED_RED_Pin,GPIO_PIN_RESET);
	HAL_GPIO_WritePin(LED_GREEN_GPIO_Port,LED_GREEN_Pin,GPIO_PIN_RESET);
	for(;;){
		//HAL_GPIO_TogglePin(LED_GREEN_GPIO_Port,LED_GREEN_Pin);
		WS_WriteAll_RGB(0,0,0);
		if(key5==0 || key6==0){
			test_mode();
		}
		else{
			game_mode();
		}
		WS_Load();	
			
		osDelay(10);
		HAL_TIM_PWM_Stop_DMA(&htim8,TIM_CHANNEL_1);
	}
}

void game_mode(void)   //锟斤拷锟斤拷模式
{
	if(key1){
		WS281x_SetPixelRGB(7,5,0,0);
	}
	else{
		WS281x_SetPixelRGB(7,0,0,0);
	}
	
	if(key2){
		WS281x_SetPixelRGB(6,5,0,0);
	}
	else{
		WS281x_SetPixelRGB(6,0,0,0);
	}
	
	if(key3){
		WS281x_SetPixelRGB(5,5,0,0);
	}
	else{
		WS281x_SetPixelRGB(5,0,0,0);
	}
	
	if(key4){
		WS281x_SetPixelRGB(4,5,0,0);
	}
	else{
		WS281x_SetPixelRGB(4,0,0,0);
	}
	
	if(key7){
		WS281x_SetPixelRGB(3,5,0,0);
	}
	else{
		WS281x_SetPixelRGB(3,0,0,0);
	}
	
	if(wheel_num > 0){
		WS281x_SetPixelRGB(2,0,wheel_num,0);
	}
	else{
		WS281x_SetPixelRGB(2,0,0,-wheel_num);
	}
	
	WS281x_SetPixelRGB(1,5,0,5);
	WS281x_SetPixelRGB(0,5,0,5);
	
}

void test_mode(void)  //锟斤拷锟斤拷模式
{
	if(key1){
		WS281x_SetPixelRGB(7,5,0,0);
	}
	else{
		WS281x_SetPixelRGB(7,0,0,0);
	}
	
	if(key2){
		WS281x_SetPixelRGB(6,5,0,0);
	}
	else{
		WS281x_SetPixelRGB(6,0,0,0);
	}
	
	if(key3){
		WS281x_SetPixelRGB(5,5,0,0);
	}
	else{
		WS281x_SetPixelRGB(5,0,0,0);
	}
	
	if(key4){
		WS281x_SetPixelRGB(4,5,0,0);
	}
	else{
		WS281x_SetPixelRGB(4,0,0,0);
	}
	
	if(key7){
		WS281x_SetPixelRGB(3,5,0,0);
	}
	else{
		WS281x_SetPixelRGB(3,0,0,0);
	}
	
	if(wheel_num > 0){
		WS281x_SetPixelRGB(2,0,wheel_num,0);
	}
	else{
		WS281x_SetPixelRGB(2,0,0,-wheel_num);
	}
	
	WS281x_SetPixelRGB(1,5,5,5);
	WS281x_SetPixelRGB(0,5,5,5);
}

void WS_Load(void)
{
	HAL_TIM_PWM_Start_DMA(&htim8, TIM_CHANNEL_1, (uint32_t *)send_Buf, NUM);
}

void WS_CloseAll(void)
{
	uint16_t i;
	for (i = 0; i < PIXEL_NUM * 24; i++)
		send_Buf[i] = WS0; // 写锟斤拷锟竭硷拷0锟斤拷占锟秸憋拷
	for (i = PIXEL_NUM * 24; i < NUM; i++)
		send_Buf[i] = 0; // 占锟秸比憋拷为0锟斤拷全为锟酵碉拷平
	WS_Load();
}

void WS_WriteAll_RGB(uint8_t n_R, uint8_t n_G, uint8_t n_B)
{
	uint16_t i, j;
	uint8_t dat[24];
	// 锟斤拷RGB锟斤拷锟捷斤拷锟斤拷转锟斤拷
	for (i = 0; i < 8; i++)
	{
		dat[i] = ((n_G & 0x80) ? WS1 : WS0);
		n_G <<= 1;
	}
	for (i = 0; i < 8; i++)
	{
		dat[i + 8] = ((n_R & 0x80) ? WS1 : WS0);
		n_R <<= 1;
	}
	for (i = 0; i < 8; i++)
	{
		dat[i + 16] = ((n_B & 0x80) ? WS1 : WS0);
		n_B <<= 1;
	}
	for (i = 0; i < PIXEL_NUM; i++)
	{
		for (j = 0; j < 24; j++)
		{
			send_Buf[i * 24 + j] = dat[j];
		}
	}
	for (i = PIXEL_NUM * 24; i < NUM; i++)
		send_Buf[i] = 0; // 占锟秸比憋拷为0锟斤拷全为锟酵碉拷平
	//WS_Load();
}

uint32_t WS281x_Color(uint8_t red, uint8_t green, uint8_t blue)
{
	return green << 16 | red << 8 | blue;
}

void WS281x_SetPixelColor(uint16_t n, uint32_t GRBColor)
{
	uint8_t i;
	if (n < PIXEL_NUM)
	{
		for (i = 0; i < 24; ++i)
			send_Buf[24 * n + i] = (((GRBColor << i) & 0X800000) ? WS1 : WS0);
	}
}

void WS281x_SetPixelRGB(uint16_t n, uint8_t red, uint8_t green, uint8_t blue)
{
	uint8_t i;

	if (n < PIXEL_NUM)
	{
		for (i = 0; i < 24; ++i)
			send_Buf[24 * n + i] = (((WS281x_Color(red, green, blue) << i) & 0X800000) ? WS1 : WS0);
	}
}


uint32_t Wheel(uint8_t WheelPos)
{
	WheelPos = 255 - WheelPos;
	if (WheelPos < 85)
	{
		return WS281x_Color(255 - WheelPos * 3, 0, WheelPos * 3);
	}
	if (WheelPos < 170)
	{
		WheelPos -= 85;
		return WS281x_Color(0, WheelPos * 3, 255 - WheelPos * 3);
	}
	WheelPos -= 170;
	return WS281x_Color(WheelPos * 3, 255 - WheelPos * 3, 0);
}
















