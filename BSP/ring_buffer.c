/**
 ******************************************************************************
 * @file    ring_buffer.c
 * @brief   【阶段 3 · 关卡 3.1】通用单生产者-单消费者 (SPSC) 无锁环形缓冲池实现
 ******************************************************************************
 */
#include "ring_buffer.h"
#include "stm32f1xx.h" /* 引入 __DMB() 内存屏障指令，保障无锁 SPSC 可见性 */
#include <string.h>

/**
 * @brief  初始化环形缓冲池控制块并绑定外部存储数组
 * @param  rb   环形缓冲池控制块指针
 * @param  buf  外部字节数组首地址
 * @param  size 外部字节数组容量（必须为 2 的幂次）
 * @retval true: 初始化成功; false: 参数非法
 */
bool RingBuf_Init(RingBuf_t *rb, uint8_t *buf, uint32_t size)
{
    if ((rb == NULL) || (buf == NULL) || (!RING_BUF_IS_POW2(size))) {
        return false;
    }

    rb->buf      = buf;
    rb->size     = size;
    rb->mask     = size - 1UL;
    rb->head     = 0UL;
    rb->tail     = 0UL;
    rb->overflow = 0UL;
    return true;
}

/**
 * @brief  清空缓冲池读写指针与溢出计数
 * @param  rb 环形缓冲池控制块指针
 */
void RingBuf_Reset(RingBuf_t *rb)
{
    if (rb == NULL) {
        return;
    }

    rb->head     = 0UL;
    rb->tail     = 0UL;
    rb->overflow = 0UL;
}

/**
 * @brief  查询当前缓冲池内已存的可读字节数
 * @param  rb 环形缓冲池控制块指针
 * @retval uint32_t 当前可读字节数
 */
uint32_t RingBuf_GetUsed(const RingBuf_t *rb)
{
    if (rb == NULL) {
        return 0UL;
    }

    /* 利用无符号 32 位整型减法回绕特性：即便 head 溢出归 0，(head - tail) 仍精确等于已存字节数 */
    return (rb->head - rb->tail);
}

/**
 * @brief  查询当前缓冲池剩余可写入的空闲字节数
 * @param  rb 环形缓冲池控制块指针
 * @retval uint32_t 当前剩余可写字节数
 */
uint32_t RingBuf_GetFree(const RingBuf_t *rb)
{
    if (rb == NULL) {
        return 0UL;
    }

    return (rb->size - (rb->head - rb->tail));
}

/**
 * @brief  【核心承重墙 · 生产者灌水】向环形缓冲池写入一段字节流（自动处理跨尾折返与内存屏障）
 * @space  [第二层·数据缓冲与协议引擎 -> 蓄水池入水口]
 * @time   [中断态/回调态] 串口 DMA+IDLE 中断收到新数据后立即调用，耗时仅微秒级
 * @social 上游: USART1 IDLE/DMA 中断 (阶段3)、LwIP/SPI 接收回调 (阶段5/6)
 *         下游: 写入 rb->buf 后经 __DMB() 屏障推进 rb->head，通知下游消费者有新数据可读
 * @param  rb   环形缓冲池控制块指针
 * @param  data 待写入的源数据首地址
 * @param  len  期望写入的字节数
 * @retval uint32_t 实际成功写入的字节数
 */
uint32_t RingBuf_Write(RingBuf_t *rb, const uint8_t *data, uint32_t len)
{
    uint32_t free_space;
    uint32_t write_len;
    uint32_t head_idx;
    uint32_t first_part;

    if ((rb == NULL) || (rb->buf == NULL) || (data == NULL) || (len == 0UL)) {
        return 0UL;
    }

    /* 1. 计算当前可用空闲空间，若发生溢出则截断并累计溢出诊断计数 */
    free_space = rb->size - (rb->head - rb->tail); // 无符号 32 位减法天然免疫溢出回绕
    if (len > free_space) {
        rb->overflow += (len - free_space);
        write_len = free_space;
    } else {
        write_len = len;
    }

    if (write_len == 0UL) {
        return 0UL;
    }

    /* 2. 计算物理写下标，并将跨数组末尾的写入拆分为前后两段 memcpy */
    head_idx   = rb->head & rb->mask; // 算出当前在数组里的落脚点
    first_part = rb->size - head_idx; // 算出从落脚点到数组末尾，还剩几个格子
    if (first_part > write_len) {
        first_part = write_len; // 如果尾巴够装，就不需要切两段了
    }

    memcpy(&rb->buf[head_idx], data, first_part); // 第一段：塞到数组末尾
    if (write_len > first_part) {
        memcpy(&rb->buf[0], &data[first_part], write_len - first_part); // 第二段：剩下的绕回 buf[0]
    }

    /* [坐标: 空间=M7乱序内核无锁屏障 | 时间=数据写完之后、head推进之前 | 关系=防消费者读到半成品]
     * 数据内存屏障 __DMB()：强制确保上面 memcpy 的字节全部落入 SRAM 后，才允许更新 head，
     * 防止 Cortex-M7 编译器或硬件写缓冲重排导致主循环看到新 head 却读到旧数据！ */
    __DMB();
    rb->head += write_len;

    return write_len;
}

/**
 * @brief  【核心承重墙 · 消费者偷看】从读指针偏移处偷看指定长度数据（不移动 tail 指针）
 * @space  [第二层·数据缓冲与协议引擎 -> 蓄水池透明观察窗]
 * @time   [主循环解析态] 协议状态机检查帧头 (Cmd)、总长度 (TotalLen) 与校验整帧 CRC 前调用
 * @social 上游: iap_protocol 协议解析引擎（复刻 Qt FrameParser 五道防线）
 *         下游: 无损读取 rb->buf 内容（自动处理跨尾折返），不修改 tail，便于半包蓄水与错帧滑窗
 * @param  rb      环形缓冲池控制块指针
 * @param  offset  相对当前读指针 tail 的起始偏移字节数
 * @param  out_buf 接收偷看数据的外部缓冲区
 * @param  len     期望偷看的字节数
 * @retval uint32_t 实际偷看到的字节数
 */
uint32_t RingBuf_Peek(const RingBuf_t *rb, uint32_t offset, uint8_t *out_buf, uint32_t len)
{
    uint32_t used;
    uint32_t peek_len;
    uint32_t start_idx;
    uint32_t first_part;

    if ((rb == NULL) || (rb->buf == NULL) || (out_buf == NULL) || (len == 0UL)) {
        return 0UL;
    }

    used = rb->head - rb->tail;
    if (offset >= used) {
        return 0UL;
    }

    /* 读屏障：确保在读取 rb->head 之后，从 rb->buf 读到的是生产者已落盘的最新字节 */
    __DMB();

    peek_len = used - offset;
    if (peek_len > len) {
        peek_len = len;
    }

    /* 计算偏移后的物理下标，自动处理跨缓冲区尾部折返 */
    start_idx  = (rb->tail + offset) & rb->mask;
    first_part = rb->size - start_idx;
    if (first_part > peek_len) {
        first_part = peek_len;
    }

    memcpy(out_buf, &rb->buf[start_idx], first_part);
    if (peek_len > first_part) {
        memcpy(&out_buf[first_part], &rb->buf[0], peek_len - first_part);
    }

    return peek_len;
}

/**
 * @brief  【核心承重墙 · 零拷贝滑窗】将读指针 tail 向前推进指定字节数（O(1) 丢弃噪声或已处理帧）
 * @space  [第二层·数据缓冲与协议引擎 -> 蓄水池排水阀]
 * @time   [主循环解析态] 遇到伪帧头丢弃 1 字节，或整帧校验通过后切除 totalLen 字节时调用
 * @social 上游: iap_protocol 协议解析引擎
 *         下游: 仅修改消费者独占的 rb->tail，释放空间给上游中断继续灌水，零 memmove 开销
 * @param  rb  环形缓冲池控制块指针
 * @param  len 期望丢弃/推进的字节数
 * @retval uint32_t 实际推进的字节数
 */
uint32_t RingBuf_Drop(RingBuf_t *rb, uint32_t len)
{
    uint32_t used;
    uint32_t drop_len;

    if ((rb == NULL) || (len == 0UL)) {
        return 0UL;
    }

    used     = rb->head - rb->tail;
    drop_len = (len > used) ? used : len;

    /* [坐标: 空间=零拷贝滑窗阀门 | 时间=数据消费完毕后 | 关系=归还空闲空间给上游中断]
     * 先执行 __DMB() 确保消费者对数据的读取已彻底完成，再推进 tail 释放槽位 */
    __DMB();
    rb->tail += drop_len;

    return drop_len;
}

/**
 * @brief  从缓冲池队首读取并消耗指定长度数据（等价于 Peek(0) + Drop）
 * @param  rb      环形缓冲池控制块指针
 * @param  out_buf 接收数据的外部缓冲区
 * @param  len     期望读取的字节数
 * @retval uint32_t 实际读出的字节数
 */
uint32_t RingBuf_Read(RingBuf_t *rb, uint8_t *out_buf, uint32_t len)
{
    uint32_t read_len = RingBuf_Peek(rb, 0UL, out_buf, len);
    if (read_len > 0UL) {
        (void)RingBuf_Drop(rb, read_len);
    }
    return read_len;
}
