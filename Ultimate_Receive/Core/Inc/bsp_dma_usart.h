#ifndef __BSP_DMA_USART_H_
#define __BSP_DMA_USART_H_

#include "main.h"
#include "usart.h"
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <stdio.h>

#include "bsp_led.h"

#define DMA_RX_BUF_SIZE 1024  // DMA 接收缓冲区大小（可按需修改）
#define RING_QUEUE_SIZE DMA_RX_BUF_SIZE

/* ========== segment queue，用于保存每次中断写入队列的段长度 ========== */
#define SEG_Q_SIZE  64   /* 根据预期每秒中断次数/包数调整 */

typedef struct {
    uint16_t wrIdx;  // 写索引
    uint16_t rdIdx;  // 读索引
    uint16_t size;   // 队列容量
    uint8_t *buf;    // 缓冲区指针
} ring_queue_t;

/* 初始化：传入要绑定的 UART 句柄（例如 &huart1） */
void BSP_DMA_USART_Init(UART_HandleTypeDef *huart);

/* 启动 ReceiveToIdle DMA（仅需调用一次） */
HAL_StatusTypeDef BSP_DMA_USART_Start(void);

/* 主循环调用：处理队列并把数据交给处理回调（内部会读队列并调用 DataHandler） */
void BSP_DMA_USART_Process(void);

/* 获取队列已用字节数（主循环使用） */
uint16_t BSP_DMA_USART_Available(void);

/* 从环形队列中读取数据（主循环可以直接调用） */
uint16_t BSP_DMA_USART_Read(uint8_t *outBuf, uint16_t maxlen);

/* 写入到队列（供回调内部调用或外部直接调用） */
bool write_block_queue(ring_queue_t *queue, const uint8_t *data, uint16_t len);

/* 弱回调：当主循环从队列读取数据后会调用此函数进行处理。
   用户在自己的代码中可以实现同名函数以覆盖（链接器弱符号），
   或者在 bsp_dma_usart.c 中修改默认实现。 */
void BSP_DMA_USART_DataHandler(uint8_t *data, uint16_t len);

int fputc(int ch, FILE *f);
#endif /* __BSP_DMA_USART_H_ */
