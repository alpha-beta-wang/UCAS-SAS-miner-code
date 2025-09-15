/*
*	版本：1.0
*	修改日期：2023.3.30
* 作者：PFA SWS
* 说明：此文件存放串口数据收发处理函数
*
* 通信协议:
* 完整数据包: 帧头+功能字+数据+帧尾
*
* 帧头: 0x0b 0x0c 
* 帧尾: 0x0d 0x0a
*
* 功率功能字: 0x0a
* 换挡功能字: 0x0b
* 等级功能字: 0x0c
* 能量功能字: 0x11
*
* 功率数据: 4byte(实际功率×1000)
* 换挡数据: 1byte(电容档: 0xcc 电池档: 0xcd)
* 等级数据: 1byte(等级1-3对应0x01-0x03)
* 电容电压过低警告数据: 0x99
*/

#include "comm.h"
#include <string.h>


/*串口数据接收初始化*/
void USART_Data_Rx_Init(USART_RX_TypeDef* p)
{
	p->rx_temp = 0;
	p->rxCnt = 0;
	memset(p->rxBuf, 0, RXBUFLEN);
}

/*串口协议初始化*/
void USART_Agreement_Init(USART_AGREEMENT_TypeDef* p)
{
//	p->head1 = 0x0b;
//	p->head2 = 0x0c;
//	p->end1 = 0x0d;
//	p->end2 = 0x0a;
	p->head1 = 0x0D;
	p->head2 = 0x0A;
	p->end1 = 0x0D;
	p->end2 = 0x0A;
}

/*串口数据接收*/
USART_RX_FLAG_Typedef USART_Data_RxState(USART_RX_TypeDef* p, USART_AGREEMENT_TypeDef* q)
{
	p->rxBuf[p->rxCnt++] = p->rx_temp;
	if(p->rxCnt >= 2)
	{
		if(p->rxBuf[0] !=  q->head1 || p->rxBuf[1] !=  q->head2)
		{
			p->rxCnt = 0;
			return RX_ERROR;
		}
		if(p->rxBuf[p->rxCnt-1] == q->end2 && p->rxBuf[p->rxCnt-2] == q->end1)
		{
			p->rxCnt = 0;
			return RX_OK;
		}
	}
	return RX_BUSY;
}






