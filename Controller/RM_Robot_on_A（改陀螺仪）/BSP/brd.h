#ifndef __BRD_H
#define __BRD_H

#include "main.h"

typedef unsigned          char uint8_t;
typedef unsigned short     int uint16_t;
typedef unsigned           int uint32_t;

void key_board_change(void);
void key_board_init(void);

typedef enum 
{
		/*------------------------- HID report data -------------------------*/
		// hidbuffer[1]
		LEFT_CTRL = -8,LEFT_SHIFT = -7,LEFT_ALT = -6,LEFT_GUI = -5,
		RIGHT_CTRL = -4,RIGHT_SHIFT = -3,RIGHT_ALT = -2,RIGHT_GUI = -1,
		// hidbuffer[2]
		RESERVED = 0,ERROR_ROLL_OVER,POST_FAIL,ERROR_UNDEFINED,A,B,C,D,
		// hidbuffer[3]
		E,F,G,H,I,J,K,L,
		// hidbuffer[4]
		M,N,O,P,Q,R,S,T,
		// hidbuffer[5]
		U,V,W,X,Y,Z,NUM_1/*1!*/,NUM_2/*2@*/,
		// hidbuffer[6]
		NUM_3/*3#*/,NUM_4/*4$*/,NUM_5/*5%*/,
		NUM_6/*6^*/,NUM_7/*7&*/,NUM_8/*8**/,NUM_9/*9(*/,NUM_0/*0)*/,
		// hidbuffer[7]
		ENTER,ESC,BACKSPACE,TAB,SPACE,
		MINUS/*-_*/,EQUAL/*=+*/,LEFT_U_BRACE/*[{*/,
		// hidbuffer[8]
		RIGHT_U_BRACE/*]}*/,
		BACKSLASH/*\|*/,NONE_US/**/,SEMI_COLON/*;:*/,QUOTE/*'"*/,
		GRAVE_ACCENT/*`~*/,COMMA/*,<*/,PERIOD/*.>*/,
		// hidbuffer[9]
		SLASH/*/?*/,
		CAP_LOCK,F1,F2,F3,F4,F5,F6,
		// hidbuffer[10]
		F7,F8,F9,F10,F11,F12,
		PRINT,SCROLL_LOCK,
		// hidbuffer[11]
		PAUSE,INSERT,HOME,PAGE_UP,DELETE,END,PAGE_DOWN,
		RIGHT_ARROW,
		// hidbuffer[12]
		LEFT_ARROW,DOWN_ARROW,UP_ARROW,PAD_NUM_LOCK,
		PAD_SLASH,PAD_ASTERISK,PAD_MINUS,PAD_PLUS,
		// hidbuffer[13]
		PAD_ENTER,
		PAD_NUM_1,PAD_NUM_2,PAD_NUM_3,PAD_NUM_4,PAD_NUM_5,
		PAD_NUM_6,PAD_NUM_7,
		// hidbuffer[14]
		PAD_NUM_8,PAD_NUM_9,PAD_NUM_0,
		PAD_PERIOD , NONUS_BACKSLASH,APPLICATION,POWER,PAD_EQUAL,
		// hidbuffer[15]
		F13,F14,F15,F16,F17,F18,F19,F20,
		// hidbuffer[16]
		F21,F22,F23,F24, EXECUTE,
		HELP,MENU,SELECT,

		STOP,AGAIN,UNDO,CUT,COPY,PASTE,FIND,MUTE,
		
		VOLUME_UP,VOLUME_DOWN,
		FN = 1000
		/*------------------------- HID report data -------------------------*/
}KeyCode_t;

void keyboard(uint8_t rang1,uint8_t rang2,uint8_t key1,uint8_t key2);

typedef struct{
	uint8_t NUM_0;
	uint8_t NUM_1;
	uint8_t NUM_2;
	uint8_t NUM_3;
	uint8_t NUM_4;
	uint8_t NUM_5;
	uint8_t NUM_6;
	uint8_t NUM_7;
	uint8_t NUM_8;
	uint8_t NUM_9;
	uint8_t KEY_A;
	uint8_t KEY_B;
	uint8_t KEY_C;
	uint8_t KEY_D;
	uint8_t KEY_E;
	uint8_t KEY_F;
	uint8_t KEY_G;
	uint8_t KEY_H;
	uint8_t KEY_I;
	uint8_t KEY_J;
	uint8_t KEY_K;
	uint8_t KEY_L;
	uint8_t KEY_M;
	uint8_t KEY_N;
	uint8_t KEY_O;
	uint8_t KEY_P;
	uint8_t KEY_Q;
	uint8_t KEY_R;
	uint8_t KEY_S;
	uint8_t KEY_T;
	uint8_t KEY_U;
	uint8_t KEY_V;
	uint8_t KEY_W;
	uint8_t KEY_X;
	uint8_t KEY_Y;
	uint8_t KEY_Z;
	uint8_t LEFT_SHIFT;
	uint8_t LEFT_CTRL; 
	uint8_t ENTER; //回车
	uint8_t ESC;
	uint8_t BACKSPACE; //后退
	uint8_t TAB;
	uint8_t SPACE; //空格 
}key_board_list;

#endif


