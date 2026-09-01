#ifndef __MID_LED_H
#define __MID_LED_H

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

typedef enum {
    MID_LED_1 = 0,
    MID_LED_2,
    MID_LED_COUNT
} MID_LED_ID;

void MID_LED_Write(MID_LED_ID id, bool on);
void MID_LED_Toggle(MID_LED_ID id);
bool MID_LED_ReadState(MID_LED_ID id);

#endif /* __MID_LED_H */
