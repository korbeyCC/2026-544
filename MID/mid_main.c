#include "mid_main.h"
#include "mid_Key.h"
#include "mid_signal.h"
#include "mid_TM1650.h"

void MID_Init(void)
{
    BSP_Init();
    MID_TM1650_Init();
    MID_KEY_HardwareBinding();
    MID_SIGNAL_HardwareBinding();
}
