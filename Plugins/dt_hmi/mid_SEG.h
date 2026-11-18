#ifndef __MID_SEG_H
#define __MID_SEG_H

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

void MID_SEG_Display(uint8_t *Seg_W, uint8_t *Seg_Flag, uint8_t size, uint8_t *Seg_Data);
uint8_t CharToSegIndex(char c);

#endif /* __MID_SEG_H */
