#include "mid_SEG.h"

/* 0~9, A~F, -, 空白, U, C, L, o, r, n, q 等常用字模表 (共阴段码) */
static const uint8_t SEG_Data_Tab[] = {
    0x3F, /* 0 */
    0x06, /* 1 */
    0x5B, /* 2 */
    0x4F, /* 3 */
    0x66, /* 4 */
    0x6D, /* 5 */
    0x7D, /* 6 */
    0x07, /* 7 */
    0x7F, /* 8 */
    0x6F, /* 9 */
    0x77, /* A (10) */
    0x7C, /* b (11) */
    0x39, /* C (12) */
    0x5E, /* d (13) */
    0x79, /* E (14) */
    0x71, /* F (15) */
    0x67, /* q (16) */
    0x73, /* P (17) */
    0x40, /* - (18) */
    0x00, /* 空白 (19) */
    0x38, /* L (20) */
    0x3E, /* U (21) */
    0x1C, /* u (22) */
    0x5C, /* o (23) */
    0x50, /* r (24) */
    0x76, /* H (25) */
    0x37, /* N (26) */
    0x54, /* n (27) */
};

/**
 * @brief 字符转换为字模表索引
 */
uint8_t CharToSegIndex(char c)
{
    if (c >= '0' && c <= '9') return (uint8_t)(c - '0');
    if (c == '-') return 18;
    if (c == 'E' || c == 'e') return 14;
    if (c == 'r' || c == 'R') return 24;
    if (c == 'P' || c == 'p') return 17;
    if (c == 'U' || c == 'u') return 21;
    if (c == 'D' || c == 'd') return 13;
    if (c == 'N' || c == 'n') return 27;
    if (c == 'q' || c == 'Q') return 16;
    if (c == 'A' || c == 'a') return 10;
    if (c == 'b' || c == 'B') return 11;
    if (c == 'C' || c == 'c') return 12;
    if (c == 'F' || c == 'f') return 15;
    if (c == 'H' || c == 'h') return 25;
    if (c == 'L' || c == 'l') return 20;
    return 19; /* 默认显示空白 */
}

/**
 * @brief  数码管段码数据转换 (结合小数点)
 * @param  Seg_W: 字模表索引数组
 * @param  Seg_Flag: 小数点使能数组 (1: 点亮DP, 0: 熄灭)
 * @param  size: 位数
 * @param  Seg_Data: 输出的物理段码数组
 */
void MID_SEG_Display(uint8_t *Seg_W, uint8_t *Seg_Flag, uint8_t size, uint8_t *Seg_Data)
{
    uint8_t max_tab_size = sizeof(SEG_Data_Tab) / sizeof(SEG_Data_Tab[0]);
    for (uint8_t i = 0; i < size; i++) {
        uint8_t idx = Seg_W[i];
        if (idx >= max_tab_size) {
            idx = 19; /* 超出索引显示空白 */
        }
        Seg_Data[i] = SEG_Data_Tab[idx];
        if (Seg_Flag[i]) {
            Seg_Data[i] |= 0x80; /* 点亮第 8 位 DP 点 */
        }
    }
}
