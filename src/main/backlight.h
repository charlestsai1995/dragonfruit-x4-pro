#pragma once

#include <stdint.h>
#include <stdbool.h>

typedef enum {
    BACKLIGHT_OFF    = 0,
    BACKLIGHT_LOW    = 1,
    BACKLIGHT_MEDIUM = 2,
    BACKLIGHT_HIGH   = 3,
    BACKLIGHT_LEVEL_COUNT = 4,
} backlight_level_t;

#define BACKLIGHT_WARMTH_NEUTRAL 50

void backlight_init(void);
void backlight_set_level(backlight_level_t level);
backlight_level_t backlight_get_level(void);
backlight_level_t backlight_cycle(void);
const char *backlight_level_name(backlight_level_t level);

/* Custom brightness (0..100% total) and warmth (0=cool, 50=neutral, 100=warm)
 * for console testing / future settings. */
void backlight_set_raw(int brightness_pct, int warmth_pct);
void backlight_get_status(backlight_level_t *level, int *warmth_pct,
                          uint32_t *cool_duty, uint32_t *warm_duty);

/* Power management hooks called from main.c */
void backlight_sleep(void);
void backlight_resume(void);
void backlight_shutdown(void);
