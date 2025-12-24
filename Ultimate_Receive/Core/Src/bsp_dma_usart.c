#include "bsp_dma_usart.h"


/* ========== 用户可修改的全局 / 静态缓冲区 ========== */
/* DMA rx buffer（必须是静态/全局，HAL 将写入此缓冲） */
static uint8_t dma_rx_buf[DMA_RX_BUF_SIZE];

/* 环形队列缓冲区 */
static uint8_t queue_buf[RING_QUEUE_SIZE];
static ring_queue_t queue_rx = {
    .wrIdx = 0,
    .rdIdx = 0,
    .size  = RING_QUEUE_SIZE,
    .buf   = queue_buf,
};

/* 内部句柄引用（由 Init 保存） */
static UART_HandleTypeDef *bsp_huart = NULL;

/* 事件标志，主循环检查 */
/* 如果使用rtos，可以设置信号量等等 */
static volatile uint8_t rx_event_flag = 0;
static uint32_t last_dma_rxbuf_size = 0;
uint8_t this_time_rxlen = 0;

static uint16_t seg_buf[SEG_Q_SIZE];
static volatile uint16_t seg_wr = 0;
static volatile uint16_t seg_rd = 0;
/* ========== 内部帮助函数 ========== */

/* seg 已用 / 剩余 */
static inline uint16_t seg_used(void)
{
    if (seg_wr >= seg_rd) return seg_wr - seg_rd;
    return SEG_Q_SIZE - (seg_rd - seg_wr);
}

static inline uint16_t seg_free(void)
{
    return SEG_Q_SIZE - seg_used() - 1;
}

/* 入队（在中断上下文调用），返回 true 成功 */
static bool seg_enqueue(uint16_t len)
{
    if (seg_free() == 0) return false;
    seg_buf[seg_wr] = len;
    /* 短期保护：因为主循环也会读 seg_rd，我们这里在写索引前后无需禁中断，
       但为极端安全可短禁中断更新索引（通常单字 16-bit 写在 Cortex-M3 是原子） */
    __disable_irq();
    seg_wr = (seg_wr + 1) % SEG_Q_SIZE;
    __enable_irq();
    return true;
}

/* 出队（在主循环或任务中调用），返回 true 并通过 *plen 输出长度 */
static bool seg_dequeue(uint16_t *plen)
{
    if (seg_used() == 0) return false;
    *plen = seg_buf[seg_rd];
    __disable_irq();
    seg_rd = (seg_rd + 1) % SEG_Q_SIZE;
    __enable_irq();
    return true;
}

/* 读取 DMA 剩余计数（包装） */
static inline uint16_t uart_get_dma_remain_size(UART_HandleTypeDef *huart)
{
    if (huart == NULL || huart->hdmarx == NULL) return 0;
    return (uint16_t)__HAL_DMA_GET_COUNTER(huart->hdmarx);
}

/* 队列已用大小 */
static inline uint16_t ring_used(const ring_queue_t *q)
{
    if (q->wrIdx >= q->rdIdx) return q->wrIdx - q->rdIdx;
    return q->size - (q->rdIdx - q->wrIdx);
}

/* 队列剩余可用空间（保留1字节以区分满/空） */
static inline uint16_t ring_free(const ring_queue_t *q)
{
    return q->size - ring_used(q) - 1;
}

/* 写入环形队列（支持跨尾部写入）；返回 true if 写入成功；否则 false（空间不足） */
bool write_block_queue(ring_queue_t *queue, const uint8_t *data, uint16_t len)
{
    if (len == 0) return true;
    uint16_t free_space = ring_free(queue);
    if (free_space < len || seg_free() == 0) {
        return false;
    }

    uint16_t tail = queue->size - queue->wrIdx;
    if (tail >= len) {
        memcpy(&queue->buf[queue->wrIdx], data, len);
        queue->wrIdx = (queue->wrIdx + len) % queue->size;
    } else {
        memcpy(&queue->buf[queue->wrIdx], data, tail);
        memcpy(&queue->buf[0], data + tail, len - tail);
        queue->wrIdx = (len - tail) % queue->size;
    }
    return true;
}

/* 从队列读取数据到 outBuf，最多读取 maxlen，返回实际读取字节数 */
/* 注意：为了避免与 ISR 写发生竞态，更新 rdIdx 时短时禁用中断 */
uint16_t BSP_DMA_USART_Read(uint8_t *outBuf, uint16_t maxlen)
{
    uint16_t used = ring_used(&queue_rx);
    if (used == 0) return 0;
    uint16_t to_read = (maxlen <= used) ? maxlen : used;

    uint16_t tail = queue_rx.size - queue_rx.rdIdx;
    if (tail >= to_read) {
        memcpy(outBuf, &queue_rx.buf[queue_rx.rdIdx], to_read);
        // 更新 rdIdx (保护)
        __disable_irq();
        queue_rx.rdIdx = (queue_rx.rdIdx + to_read) % queue_rx.size;
        __enable_irq();
    } else {
        memcpy(outBuf, &queue_rx.buf[queue_rx.rdIdx], tail);
        memcpy(outBuf + tail, &queue_rx.buf[0], to_read - tail);
        __disable_irq();
        queue_rx.rdIdx = (to_read - tail) % queue_rx.size;
        __enable_irq();
    }
    return to_read;
}

/* 返回队列已用字节数 */
uint16_t BSP_DMA_USART_Available(void)
{
    return ring_used(&queue_rx);
}

int fputc(int ch, FILE *f)
{
	/* 发送一个字节数据到串口DEBUG_USART */
	HAL_UART_Transmit(&huart2, (uint8_t *)&ch, 1, 1000);	
	
	return (ch);
}

/* ========== 对外 API ========== */

/* 初始化：保存 huart 指针（不启动 DMA） */
void BSP_DMA_USART_Init(UART_HandleTypeDef *huart)
{
    bsp_huart = huart;
    /* 清状态 */
    rx_event_flag = 0;
    queue_rx.wrIdx = 0;
    queue_rx.rdIdx = 0;
    memset(queue_rx.buf, 0, queue_rx.size);
}

/* 启动 HAL_UARTEx ReceiveToIdle DMA（一旦启动即可持续触发回调） */
HAL_StatusTypeDef BSP_DMA_USART_Start(void)
{
    if (bsp_huart == NULL) return HAL_ERROR;
    /* 调用 HAL 的扩展 API（确保 HAL 支持 HAL_UARTEx_ReceiveToIdle_DMA） */
    return HAL_UARTEx_ReceiveToIdle_DMA(bsp_huart, dma_rx_buf, DMA_RX_BUF_SIZE);
}

/* 主循环调用：把环形队列中的数据批量读出并交给处理回调 */
void BSP_DMA_USART_Process(void)
{
	if(rx_event_flag == 1)
	{
   uint8_t tmp[256];
   while (BSP_DMA_USART_Available() > 0)
   {
       uint16_t n = BSP_DMA_USART_Read(tmp, sizeof(tmp));
				printf("n:%d,this_time_rxlen:%d\n",n,this_time_rxlen);
       if (n > 0) {
           /* 把数据交给弱符号回调处理（用户可以在工程中覆盖此函数） */
           BSP_DMA_USART_DataHandler(tmp, n);
       } else {
           break;
       }
   }
		rx_event_flag = 0;
	}
 /* 清事件标志（若你想保留可选） */
}

// void BSP_DMA_USART_Process(void)
// {
//     uint8_t tmp[256];
//     uint16_t seglen;

//     /* 只有当 rx_event_flag 置位才循环处理段队列 */
//     if (rx_event_flag == 0) return;

//     while (seg_used() > 0)
//     {
//         if (!seg_dequeue(&seglen)) break; /* 取不到段长度，退出 */
//         /* 防护：seglen 不能超过 tmp 大小或队列已用 */
//         if (seglen > sizeof(tmp)) {
//             /* 如果包更大，应分块读取或扩大 tmp；这里先限速并分块处理 */
//             uint16_t remaining = seglen;
//             while (remaining) {
//                 uint16_t chunk = (remaining > sizeof(tmp)) ? sizeof(tmp) : remaining;
//                 uint16_t readn = BSP_DMA_USART_Read(tmp, chunk);
//                 if (readn != chunk) {
//                     /* 严重异常：队列状态不一致 */
//                     break;
//                 }
//                 BSP_DMA_USART_DataHandler(tmp, readn);
//                 remaining -= readn;
//             }
//         } else {
//             uint16_t readn = BSP_DMA_USART_Read(tmp, seglen);
//             if (readn != seglen) {
//                 /* 异常：队列数据不一致（理论上不该发生），可以记录并继续 */
//                 // error_count++;
//                 continue;
//             }
//             BSP_DMA_USART_DataHandler(tmp, readn);
//         }
//     }

//     rx_event_flag = 0;
// }

/* ========== 默认弱回调（用户可在项目中定义同名函数覆盖） ========== */
//__weak void BSP_DMA_USART_DataHandler(uint8_t *data, uint16_t len)
//{
//    /* 默认实现：什么也不做。用户应在工程中实现该函数来解析 AT 回应或其它协议。 */
//    (void)data;
//    (void)len;
//}


void BSP_DMA_USART_DataHandler(uint8_t *data, uint16_t len)
{
    if (len == 0) return;

    // 直接把原始数据一次性发到调试串口（阻塞，快速）
    HAL_UART_Transmit(&huart2, data, len, 100); // timeout 可调

    // 可选：发送换行并打印索引
    const char nl[] = "\r\n";
    HAL_UART_Transmit(&huart2, (uint8_t*)nl, sizeof(nl)-1, 10);

    // 打印索引（一次性打印）
    char idxbuf[64];
    int L = snprintf(idxbuf, sizeof(idxbuf), "wrIdx:%u, rdIdx:%u\r\n",
                     queue_rx.wrIdx, queue_rx.rdIdx);
    if (L > 0) HAL_UART_Transmit(&huart2, (uint8_t*)idxbuf, L, 50);
}


/* ========== HAL 回调覆盖：HAL_UARTEx_RxEventCallback ======= */
/* 注意：该函数会被 HAL 在发生 ReceiveToIdle 事件时调用（Size 参数有效） */
/* 这里直接把 dma_rx_buf[0..Size-1] 写入环形队列（使用 write_block_queue） */
/* 完整的 HAL_UARTEx_RxEventCallback（直接使用 Size） */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
		LED3_TOGGLE;
    /* Size 表示本次事件中新到的字节数（HAL 已计算）
       如果 Size 为 0，直接返回（无新数据） */
		uint16_t size_to_handle = 0;
		HAL_UART_RxEventTypeTypeDef ev = HAL_UARTEx_GetRxEventType(huart); 
	
		size_to_handle = Size - last_dma_rxbuf_size;
	  if (size_to_handle == 0) {
			return;
    }
		
	  bool ok = write_block_queue(&queue_rx, (const uint8_t *)&dma_rx_buf[last_dma_rxbuf_size], size_to_handle);
		
    /* --- 写入环形队列（快速，不做耗时操作） --- */
    if (!ok) 
		{
        /* 队列空间不足：默认策略为“丢弃新数据并记统计” */
        // 你可以定义一个溢出计数器供主循环查看/打印
        // static volatile uint32_t dma_overflow_count; (在文件顶部定义)
        // dma_overflow_count++;

        /* 如果你想改成覆盖最老数据（保留最近的数据），可替换为下面的覆盖策略：
           // 1) 计算缺少空间
           uint16_t need = Size - ring_free(&queue_rx);
           // 2) 增加 rdIdx（丢弃最旧数据）以腾出空间（短时禁中断保护）
           __disable_irq();
           queue_rx.rdIdx = (queue_rx.rdIdx + need) % queue_rx.size;
           __enable_irq();
           // 3) 再调用 write_block_queue(...) 将最近数据写入
         */
    } 
		else 
		{
			/* 成功写入后设置事件标志：主循环会看到并调用 BSP_DMA_USART_Process() */
			/* 如果使用rtos，可以设置信号量等等 */
      rx_event_flag = 1;
			seg_enqueue(size_to_handle);
    }
		
		if (ev == HAL_UART_RXEVENT_IDLE || ev == HAL_UART_RXEVENT_HT) 
		{
			last_dma_rxbuf_size = Size;
		} 
		else if (ev == HAL_UART_RXEVENT_TC) 
		{
			last_dma_rxbuf_size = 0;
		}

    /* 注意：
       - 不要在此处调用 HAL_UART_Transmit/printf（可能阻塞/重入）；
       - 也不要做复杂解析，回调应尽快返回；
       - 主循环应负责从队列中读取并解析（例如按行、查找 OK、ERROR 等）。
    */
}

/* ========== 结束文件 ========== */
