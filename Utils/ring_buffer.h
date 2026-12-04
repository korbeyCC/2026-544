/**
 ******************************************************************************
 * @file    ring_buffer.h
 * @brief   【阶段 3 · 关卡 3.1】通用单生产者-单消费者 (SPSC) 无锁环形缓冲池
 * @note    面向 STM32H743 多通道 IAP/OTA 架构设计：
 *          - 容量强制为 2 的幂次，采用位掩码 (& mask) 替代取模 (%)；
 *          - 生产者(中断)仅改 head，消费者(主循环)仅改 tail，天然无锁；
 *          - 提供 Peek(偷看) + Drop(零拷贝滑窗) 接口，无缝衔接协议五道防线。
 ******************************************************************************
 */
#ifndef __RING_BUFFER_H__
#define __RING_BUFFER_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

/* ==========================================================================
 * 1. 默认推荐池容量与静态检查宏
 * ========================================================================== */
/* 默认 IAP 接收蓄水池大小：4096 B (2^12)，可同时吞下近 4 个 1034B 满载固件分包 */
#define RING_BUF_DEFAULT_SIZE (4096UL)

/* 判断数值是否为 2 的正整数次幂 */
#define RING_BUF_IS_POW2(x) (((x) != 0UL) && (((x) & ((x) - 1UL)) == 0UL))

/* ==========================================================================
 * 2. 核心结构体定义
 * ========================================================================== */
/**
 * @brief  【核心承重墙】单生产者-单消费者 (SPSC) 无锁环形缓冲池控制块
 * @space  [第二层·数据缓冲与协议引擎 -> 解耦蓄水池] 横跨第一层外设口岸与第二层协议解析器之间
 * @time   [全程待命] 中断态(UART/ETH/SPI)随时灌水；主循环态(开机倒计时与升级循环)随时抽水解析
 * @social 上游生产者: 阶段3 USART1 DMA+IDLE 中断 / 阶段5 LwIP TCP 回调 / 阶段6 ESP32 SPI 读取
 *         下游消费者: 阶段3 iap_protocol 协议解析状态机（Peek 预检帧头 -> 验 CRC -> Drop 滑动推进）
 */
typedef struct
{
    uint8_t *buf;               /* 外部传入的底层字节存储区首地址 */
    uint32_t size;              /* 缓冲区总容量（必须为 2 的幂次，如 4096） */
    uint32_t mask;              /* 位运算折返掩码（固定等于 size - 1） */
    volatile uint32_t head;     /* 写指针（单调递增，仅生产者修改，物理下标 = head & mask） */
    volatile uint32_t tail;     /* 读指针（单调递增，仅消费者修改，物理下标 = tail & mask） */
    volatile uint32_t overflow; /* 历史溢出丢弃字节计数（用于现场排雷诊断） */
} RingBuf_t;

/* ==========================================================================
 * 3. 核心接口声明
 * ========================================================================== */

/**
 * @brief  初始化环形缓冲池控制块并绑定外部存储数组
 * @param  rb   环形缓冲池控制块指针
 * @param  buf  外部字节数组首地址
 * @param  size 外部字节数组容量（必须为 2 的幂次，如 16、1024、4096）
 * @retval true: 初始化成功; false: 指针为空或容量不是 2 的幂次
 */
bool RingBuf_Init(RingBuf_t *rb, uint8_t *buf, uint32_t size);

/**
 * @brief  清空缓冲池读写指针与溢出计数（仅在初始化或无并发读写时调用）
 * @param  rb 环形缓冲池控制块指针
 */
void RingBuf_Reset(RingBuf_t *rb);

/**
 * @brief  查询当前缓冲池内已存的可读字节数（利用无符号减法自然处理 32 位溢出回绕）
 * @param  rb 环形缓冲池控制块指针
 * @retval uint32_t 当前可读字节数
 */
uint32_t RingBuf_GetUsed(const RingBuf_t *rb);

/**
 * @brief  查询当前缓冲池剩余可写入的空闲字节数
 * @param  rb 环形缓冲池控制块指针
 * @retval uint32_t 当前剩余可写字节数
 */
uint32_t RingBuf_GetFree(const RingBuf_t *rb);

/**
 * @brief  【核心承重墙 · 生产者灌水】向环形缓冲池写入一段字节流（自动处理跨尾折返与内存屏障）
 * @space  [第二层·数据缓冲与协议引擎 -> 蓄水池入水口]
 * @time   [中断态/回调态] 串口 DMA+IDLE 中断收到新数据后立即调用，耗时仅微秒级
 * @social 上游: USART1 IDLE/DMA 中断 (阶段3)、LwIP/SPI 接收回调 (阶段5/6)
 *         下游: 写入 rb->buf 后经 __DMB() 屏障推进 rb->head，通知下游消费者有新数据可读
 * @param  rb   环形缓冲池控制块指针
 * @param  data 待写入的源数据首地址
 * @param  len  期望写入的字节数
 * @retval uint32_t 实际成功写入的字节数（若空间不足则截断写入并累加 overflow 计数）
 */
uint32_t RingBuf_Write(RingBuf_t *rb, const uint8_t *data, uint32_t len);

/**
 * @brief  【核心承重墙 · 消费者偷看】从读指针偏移处偷看指定长度数据（不移动 tail 指针）
 * @space  [第二层·数据缓冲与协议引擎 -> 蓄水池透明观察窗]
 * @time   [主循环解析态] 协议状态机检查帧头 (Cmd)、总长度 (TotalLen) 与校验整帧 CRC 前调用
 * @social 上游: iap_protocol 协议解析引擎（复刻 Qt FrameParser 五道防线）
 *         下游: 无损读取 rb->buf 内容（自动处理跨尾折返），不修改 tail，便于半包蓄水与错帧滑窗
 * @param  rb      环形缓冲池控制块指针
 * @param  offset  相对当前读指针 tail 的起始偏移字节数（0 表示从队首开始偷看）
 * @param  out_buf 接收偷看数据的外部缓冲区
 * @param  len     期望偷看的字节数
 * @retval uint32_t 实际偷看到的字节数（若 offset + len 超出已存数据，则按实际可读量返回）
 */
uint32_t RingBuf_Peek(const RingBuf_t *rb, uint32_t offset, uint8_t *out_buf, uint32_t len);

/**
 * @brief  【核心承重墙 · 零拷贝滑窗】将读指针 tail 向前推进指定字节数（O(1) 丢弃噪声或已处理帧）
 * @space  [第二层·数据缓冲与协议引擎 -> 蓄水池排水阀]
 * @time   [主循环解析态] 遇到伪帧头丢弃 1 字节，或整帧校验通过后切除 totalLen 字节时调用
 * @social 上游: iap_protocol 协议解析引擎
 *         下游: 仅修改消费者独占的 rb->tail，释放空间给上游中断继续灌水，零 memmove 开销
 * @param  rb  环形缓冲池控制块指针
 * @param  len 期望丢弃/推进的字节数（超过当前可读量时自动钳位为当前可读量）
 * @retval uint32_t 实际推进的字节数
 */
uint32_t RingBuf_Drop(RingBuf_t *rb, uint32_t len);

/**
 * @brief  从缓冲池队首读取并消耗指定长度数据（等价于 Peek(0) + Drop）
 * @param  rb      环形缓冲池控制块指针
 * @param  out_buf 接收数据的外部缓冲区
 * @param  len     期望读取的字节数
 * @retval uint32_t 实际读出的字节数
 */
uint32_t RingBuf_Read(RingBuf_t *rb, uint8_t *out_buf, uint32_t len);

#ifdef __cplusplus
}
#endif

#endif /* __RING_BUFFER_H__ */
