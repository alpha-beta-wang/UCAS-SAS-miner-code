#ifndef __COMM_H
#define __COMM_H

#include <stdint.h>

#define RXBUFLEN 16

typedef enum
{
	RX_OK 		= 0x00U,
	RX_ERROR	= 0x01U,
	RX_BUSY		= 0x02U
}USART_RX_FLAG_Typedef;

/*串口数据接收*/
typedef struct
{
	uint8_t rx_temp;
	uint8_t rxCnt;
	uint8_t rxBuf[RXBUFLEN];
}USART_RX_TypeDef;

/*串口协议*/
typedef struct
{
	uint8_t head1;
	uint8_t head2;
	uint8_t end1;
	uint8_t end2;
}USART_AGREEMENT_TypeDef;


void USART_Data_Rx_Init(USART_RX_TypeDef*);
void USART_Agreement_Init(USART_AGREEMENT_TypeDef*);
USART_RX_FLAG_Typedef USART_Data_RxState(USART_RX_TypeDef*, USART_AGREEMENT_TypeDef*);


#endif
