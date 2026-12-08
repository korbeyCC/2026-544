#ifndef APP_SPHERE_LUT_H
#define APP_SPHERE_LUT_H

#include <stdint.h>

#define SPHERE_COLS   (15U)
#define SPHERE_ROWS   (10U)
#define SPHERE_LEDS   (150U)
#define SPHERE_ZONES  (10U)

typedef struct {
    uint8_t  theta_deg; /* 极角 (0 ~ 180°, 0=球顶, 90=赤道, 180=球底) */
    uint16_t phi_deg;   /* 经度 (0 ~ 359°) */
} APP_SphereCoord_t;

extern const APP_SphereCoord_t g_zone_coords_deg[SPHERE_ZONES];
extern const uint8_t g_zone_dist_lut[SPHERE_ZONES][SPHERE_LEDS];
extern const uint8_t g_zone_weight_lut[SPHERE_ZONES][SPHERE_LEDS];

#endif /* APP_SPHERE_LUT_H */
