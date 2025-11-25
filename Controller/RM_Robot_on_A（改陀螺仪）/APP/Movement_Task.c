#include "Movement_Task.h"
#include "Motor_cmd_Task.h"
#include "Power_cmd_Task.h"
#include "cmsis_os.h"
#include "bsp_can.h"
#include "pid.h"
#include "main.h"
#include "lcd.h"
#include "lcdapi.h"
#include "bmp.h"
#include "stm32f4xx_it.h"


extern Gyro_measure_t XYZ;

extern int key1;
extern int key2;
extern int key3;
extern int key4;
extern int key5;
extern int key6;
extern int key7;
extern int wheel_num;   //滚轮
extern int cmd_mode;
extern Move_cmd X,Y;


int change1=0;
int change2=0;

void movement_Task(void const * argument)
{
	can_filter_init();
	PID_Total_Init();
	cmd_mode = start_init_ar;
//	show_init();
  for(;;)
  {
	  if(key5==1 && key6==1){
//			show_moveit();
			show_gyro();
			if(change1 != 1){
				change1 = 1;
				change2 = 1;
			}
		}
		else{
			show_gyro();
			if(change1 != 2){
				change1 = 2;
				change2 = 1;
			} 
		}
	  if(change1 == 1 && change2 == 1){
//		  move_init();  
		  change2 = 0;
	  }
	  else if(change1 == 2 && change2 == 1){
		  show_init();
		  change2 = 0;
	  }
	  

	  //Show_picture(120,150,132,174,gImage_0,12,24);
    osDelay(1);
  }
}

void show_moveit(void)
{

	if(XYZ.roll < -60){
//		show_gyro_move();
		show_gyro_move_line(RED);
	}
	else{
		show_gyro_move_line(WHITE);
		Arrows_Right_Up(BLACK);
		Arrows_Right_Down(BLACK);
		Arrows_Left_Up(BLACK);
		Arrows_Left_Down(BLACK);
	}
}

void show_gyro_move_line(unsigned int color)
{
	Gui_DrawLine(150,120,170,120,color);
	Gui_DrawLine(160,110,160,130,color);
	Gui_DrawLine(105,120,135,120,color);
	Gui_DrawLine(185,120,215,120,color);
	Gui_DrawLine(160,65,160,95,color);
	Gui_DrawLine(160,145,160,175,color);
	
}

void show_gyro_move(void)
{
	static int num=0;
	switch(num/10)
	{
		case 0:
		{
			Arrows_Right_Up(RED);
			Arrows_Right_Down(GREEN);
			Arrows_Left_Up(GREEN);
			Arrows_Left_Down(GREEN);
			break;
		}
		case 1:
		{
			Arrows_Right_Up(GREEN);
			Arrows_Right_Down(GREEN);
			Arrows_Left_Up(RED);
			Arrows_Left_Down(GREEN);
			break;
		}
		case 2:
		{
			Arrows_Right_Up(GREEN);
			Arrows_Right_Down(GREEN);
			Arrows_Left_Up(GREEN);
			Arrows_Left_Down(RED);
			break;
		}
		case 3:
		{
			Arrows_Right_Up(GREEN);
			Arrows_Right_Down(RED);
			Arrows_Left_Up(GREEN);
			Arrows_Left_Down(GREEN);
			break;
		}
	}
	if(num++>40){
		num = 0;
	}
}

void Arrows_Left_Up(unsigned int color)      //画向左上的箭头
{
	Gui_DrawLine(100,75,100,40,color);
	Gui_DrawLine(100,75,135,75,color);
	Gui_DrawLine(105,70,105,40,color);
	Gui_DrawLine(105,70,135,70,color);	
}

void Arrows_Left_Down(unsigned int color)      //画向左下的箭头
{
	Gui_DrawLine(120,185,120,150,color);
	Gui_DrawLine(120,185,85,185,color);
	Gui_DrawLine(115,180,85,180,color);
	Gui_DrawLine(115,180,115,150,color);	
}

void Arrows_Right_Up(unsigned int color)      //画向右上的箭头
{
	Gui_DrawLine(200,55,235,55,color);
	Gui_DrawLine(200,55,200,90,color);
	Gui_DrawLine(205,60,235,60,color);
	Gui_DrawLine(205,60,205,90,color);	
}

void Arrows_Right_Down(unsigned int color)      //画向右下的箭头
{
	Gui_DrawLine(185,165,220,165,color);
	Gui_DrawLine(185,170,215,170,color);
	Gui_DrawLine(220,165,220,200,color);
	Gui_DrawLine(215,170,215,200,color);	
}

void Arrows_UP(unsigned int color)      //画向上的箭头
{
	Gui_DrawLine(160,5,135,30,color);
	Gui_DrawLine(160,5,185,30,color);
	Gui_DrawLine(160,15,140,35,color);
	Gui_DrawLine(160,15,180,35,color);	
}

void Arrows_Down(unsigned int color)      //画向下的箭头
{
	Gui_DrawLine(160,235,135,210,color);
	Gui_DrawLine(160,235,185,210,color);
	Gui_DrawLine(160,225,140,205,color);
	Gui_DrawLine(160,225,180,205,color);
}

void Arrows_Left(unsigned int color)      //画向左的箭头
{
	Gui_DrawLine(45,120,70,145,color);
	Gui_DrawLine(45,120,70,95,color);
	Gui_DrawLine(55,120,75,140,color);
	Gui_DrawLine(55,120,75,100,color);	
}

void Arrows_Right(unsigned int color)      //画向右的箭头
{
	Gui_DrawLine(275,120,250,145,color);
	Gui_DrawLine(275,120,250,95,color);
	Gui_DrawLine(265,120,245,140,color);
	Gui_DrawLine(265,120,245,100,color);	
}

void move_init(void)
{
	Lcd_Clear(BLACK);
	Gui_Circle(160,120,40,WHITE);
	Gui_Circle(160,120,39,RED);
	Gui_Circle(160,120,38,GREEN);
}

void show_init(void)
{
	Lcd_Clear(BLACK);
	show_line();
	Gui_DrawFont_GBK24(0,4,GREEN,BLACK,"Pitch:");
	Gui_DrawFont_GBK24(0,28,GREEN,BLACK,"Roll:");
	Gui_DrawFont_GBK24(0,52,RED,BLACK,"Yaw:");
	Gui_DrawFont_GBK24(160,4,YELLOW,BLACK,"P_spd:");
	Gui_DrawFont_GBK24(160,28,YELLOW,BLACK,"R_spd:");
	Gui_DrawFont_GBK24(160,52,RED,BLACK,"Y_spd:");
	Gui_DrawFont_GBK24(0,84,GREEN,BLACK,"X:");
	Gui_DrawFont_GBK24(0,108,GREEN,BLACK,"Y:");
	//
//	Gui_DrawFont_GBK24(0,0,WHITE,BLACK,"module");
}

void show_char(void)
{
	Gui_DrawFont_GBK16(0,5,GREEN,BLACK,"MODULE");
	Gui_DrawFont_GBK16(0,30,RED,BLACK,"PITCH");
	Gui_DrawFont_GBK16(0,60,RED,BLACK,"ROLL");
	Gui_DrawFont_GBK16(0,90,RED,BLACK,"YAW");
	Gui_DrawFont_GBK16(0,120,RED,BLACK,"前伸");
	Gui_DrawFont_GBK16(0,150,RED,BLACK,"横移");
	Gui_DrawFont_GBK16(0,180,RED,BLACK,"抬升");
	
	Gui_DrawFont_GBK16(54,5,RED,BLACK,"MODE");
	
	Gui_DrawFont_GBK16(54,30,RED,BLACK,"SPEED");
	Gui_DrawFont_GBK16(54,60,RED,BLACK,"ANGLE");
	Gui_DrawFont_GBK16(54,90,RED,BLACK,"SPEED");
	Gui_DrawFont_GBK16(54,120,RED,BLACK,"SPEED");
	Gui_DrawFont_GBK16(54,150,RED,BLACK,"SPEED");
	Gui_DrawFont_GBK16(54,180,RED,BLACK,"SPEED");
	
	Gui_DrawFont_GBK16(105,5,RED,BLACK,"NUM");

}

void show_line(void)
{
	//Gui_DrawLine(0,25,320,25,WHITE);
	Gui_DrawLine(50,0,50,240,BLUE);
	//Gui_DrawLine(100,0,100,240,BLUE);
}

void show_gyro(void)
{
	//Gui_DrawFont_Num16(50,0,RED,BLACK,0);
	show_angle(XYZ.pitch, 0, 0);
	show_angle(XYZ.roll, 0, 24);
	show_angle(XYZ.yaw, 0, 48);
	show_angle(XYZ.pitch_speed, 160, 0);
	show_angle(XYZ.roll_speed, 160, 24);
	show_angle(XYZ.yaw_speed, 160, 48);
	show_angle(X.true_now, 0, 80);
	show_angle(Y.true_now, 0, 104);
	
	
	
}

// 角度 个十百位 以及三位小数
void show_angle(float angle, int x, int y)
{
	int angle_int = angle*1000;
	if(angle_int > 0){
		Gui_DrawFont_GBK24(x+55,y+6,WHITE,BLACK," ");
	Gui_DrawFont_Num24(x+67,y,WHITE,BLACK,angle_int/100000);
	Gui_DrawFont_Num24(x+79,y,WHITE,BLACK,angle_int/10000%10);
	Gui_DrawFont_Num24(x+91,y,WHITE,BLACK,angle_int/1000%10);
	Gui_DrawFont_Num24(x+103,y,WHITE,BLACK,10);
	Gui_DrawFont_Num24(x+115,y,WHITE,BLACK,angle_int/100%10);
	Gui_DrawFont_Num24(x+127,y,WHITE,BLACK,angle_int/10%10);
	Gui_DrawFont_Num24(x+139,y,WHITE,BLACK,angle_int%10);
	}
	else{
		Gui_DrawFont_GBK24(x+55,y+6,WHITE,BLACK,"-");
		angle_int = -angle_int;
	Gui_DrawFont_Num24(x+67,y,WHITE,BLACK,angle_int/100000);
	Gui_DrawFont_Num24(x+79,y,WHITE,BLACK,angle_int/10000%10);
	Gui_DrawFont_Num24(x+91,y,WHITE,BLACK,angle_int/1000%10);
	Gui_DrawFont_Num24(x+103,y,WHITE,BLACK,10);
	Gui_DrawFont_Num24(x+115,y,WHITE,BLACK,angle_int/100%10);
	Gui_DrawFont_Num24(x+127,y,WHITE,BLACK,angle_int/10%10);
	Gui_DrawFont_Num24(x+139,y,WHITE,BLACK,angle_int%10);
	}
	
}














