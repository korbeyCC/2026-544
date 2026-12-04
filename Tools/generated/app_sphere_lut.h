#ifndef APP_SPHERE_LUT_H
#define APP_SPHERE_LUT_H

#include <stdint.h>

#define SPHERE_COLS   (15U)
#define SPHERE_ROWS   (10U)
#define SPHERE_LEDS   (150U)
#define SPHERE_ZONES  (10U)

extern const uint8_t g_zone_center_led[SPHERE_ZONES];
extern const uint8_t g_zone_dist_lut[SPHERE_ZONES][SPHERE_LEDS];
extern const uint8_t g_zone_weight_lut[SPHERE_ZONES][SPHERE_LEDS];

#endif /* APP_SPHERE_LUT_H */
