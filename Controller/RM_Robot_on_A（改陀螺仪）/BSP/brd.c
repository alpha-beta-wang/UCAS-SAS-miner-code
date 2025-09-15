#include "main.h"
#include "brd.h"
#include "usb_device.h"
#include "usbd_custom_hid_if.h"

uint8_t hidbuffer[17];
extern USBD_HandleTypeDef hUsbDeviceFS;
key_board_list KEY;
//https://blog.csdn.net/qq_21566881/article/details/127924503
//https://blog.csdn.net/qq_21566881/article/details/127926484

void keyboard(uint8_t rang1,uint8_t rang2,uint8_t key1,uint8_t key2)
{
  memset(hidbuffer,0,17);
	
	if(rang1<100){//w 0X20 5
		KEY.KEY_W = 1;
	}
	else if(rang1>120){//s 0X02 4  
		KEY.KEY_S = 1;
	}
	else{
		KEY.KEY_W = 0;
		KEY.KEY_S = 0;
	}
	
	if(rang2<90){//d 0X80 2
		KEY.KEY_D = 1;
	}
	else if(rang2>120){//a  0X16 2
		KEY.KEY_A = 1;
	}
	else{
		KEY.KEY_A = 0;
		KEY.KEY_D = 0;
	}
		
	key_board_change();
  USBD_CUSTOM_HID_SendReport(&hUsbDeviceFS,hidbuffer,17);
}

void key_board_change(void)
{
	hidbuffer[0] = 1;
	hidbuffer[1] = KEY.LEFT_CTRL + KEY.LEFT_SHIFT*2;
	hidbuffer[2] = KEY.KEY_A*16 + KEY.KEY_B*32 + KEY.KEY_C*64 + KEY.KEY_D*128;
	hidbuffer[3] = KEY.KEY_E + KEY.KEY_F*2 + KEY.KEY_G*4 + KEY.KEY_H*8 + KEY.KEY_I*16 + KEY.KEY_J*32 + KEY.KEY_K*64 + KEY.KEY_L*128;
	hidbuffer[4] = KEY.KEY_M + KEY.KEY_N*2 + KEY.KEY_O*4 + KEY.KEY_P*8 + KEY.KEY_Q*16 + KEY.KEY_R*32 + KEY.KEY_S*64 + KEY.KEY_T*128;
	hidbuffer[5] = KEY.KEY_U + KEY.KEY_V*2 + KEY.KEY_W*4 + KEY.KEY_X*8 + KEY.KEY_Y*16 + KEY.KEY_Z*32 + KEY.NUM_1*64 + KEY.NUM_2*128;
	hidbuffer[6] = KEY.NUM_3 + KEY.NUM_4*2 + KEY.NUM_5*4 + KEY.NUM_6*8 + KEY.NUM_7*16 + KEY.NUM_8*32 + KEY.NUM_9*64 + KEY.NUM_0*128;
	hidbuffer[7] = KEY.ENTER + KEY.ESC*2 + KEY.BACKSPACE*4 + KEY.TAB*8 + KEY.SPACE*16;
}

void key_board_init(void)
{
	KEY.BACKSPACE=0;
	KEY.ENTER=0;
	KEY.ESC=0;
	KEY.KEY_A=0;
	KEY.KEY_B=0;
	KEY.KEY_C=0;
	KEY.KEY_D=0;
	KEY.KEY_E=0;
	KEY.KEY_F=0;
	KEY.KEY_G=0;
	KEY.KEY_H=0;
	KEY.KEY_I=0;
	KEY.KEY_J=0;
	KEY.KEY_K=0;
	KEY.KEY_L=0;
	KEY.KEY_M=0;
	KEY.KEY_N=0;
	KEY.KEY_O=0;
	KEY.KEY_P=0;
	KEY.KEY_Q=0;
	KEY.KEY_R=0;
	KEY.KEY_S=0;
	KEY.KEY_T=0;
	KEY.KEY_U=0;
	KEY.KEY_V=0;
	KEY.KEY_W=0;
	KEY.KEY_X=0;
	KEY.KEY_Y=0;
	KEY.KEY_Z=0;
	KEY.LEFT_CTRL=0;
	KEY.LEFT_SHIFT=0;
	KEY.NUM_0=0;
	KEY.NUM_1=0;
	KEY.NUM_2=0;
	KEY.NUM_3=0;
	KEY.NUM_4=0;
	KEY.NUM_5=0;
	KEY.NUM_6=0;
	KEY.NUM_7=0;
	KEY.NUM_8=0;
	KEY.NUM_9=0;
	KEY.SPACE=0;
	KEY.TAB=0;
}






