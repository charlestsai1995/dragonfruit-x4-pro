#include "backlight.h"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static const char *const k_level_names[BACKLIGHT_LEVEL_COUNT] = {
    "off", "low", "medium", "high"
};

const char *backlight_level_name(backlight_level_t level)
{
    if ((unsigned)level >= BACKLIGHT_LEVEL_COUNT)
        return "unknown";
    return k_level_names[level];
}

#if CONFIG_IDF_TARGET_ESP32S3
#include "driver/ledc.h"
#include "driver/gpio.h"

static const char *TAG = "backlight";

#define PIN_FL_COOL       GPIO_NUM_8
#define PIN_FL_WARM       GPIO_NUM_9

#define FL_LEDC_MODE      LEDC_LOW_SPEED_MODE
#define FL_LEDC_TIMER     LEDC_TIMER_0
#define FL_LEDC_CH_COOL   LEDC_CHANNEL_0
#define FL_LEDC_CH_WARM   LEDC_CHANNEL_1
#define FL_LEDC_FREQ_HZ   25000
#define FL_LEDC_RES       LEDC_TIMER_11_BIT
#define FL_LEDC_MAX_DUTY  ((1u << 11) - 1u)   /* 2047 */

static const uint32_t k_level_total_duty[BACKLIGHT_LEVEL_COUNT] = {
    0, 102, 614, 2046
};

static SemaphoreHandle_t s_lock = NULL;
static bool s_inited = false;
static bool s_asleep = false;
static backlight_level_t s_level = BACKLIGHT_OFF;
static int s_warmth = BACKLIGHT_WARMTH_NEUTRAL;
static uint32_t s_total_duty = 0;
static uint32_t s_cool_duty = 0;
static uint32_t s_warm_duty = 0;

static void lock_take(void)
{
    if (s_lock)
        xSemaphoreTake(s_lock, portMAX_DELAY);
}

static void lock_give(void)
{
    if (s_lock)
        xSemaphoreGive(s_lock);
}

static void apply_channel_duty(ledc_channel_t ch, uint32_t duty)
{
    if (duty == 0) {
        ledc_stop(FL_LEDC_MODE, ch, 0);
    } else {
        ledc_set_duty(FL_LEDC_MODE, ch, duty);
        ledc_update_duty(FL_LEDC_MODE, ch);
    }
}

static void apply_duties_locked(uint32_t total_duty, int warmth_pct)
{
    if (total_duty > FL_LEDC_MAX_DUTY)
        total_duty = FL_LEDC_MAX_DUTY;
    if (warmth_pct < 0)
        warmth_pct = 0;
    if (warmth_pct > 100)
        warmth_pct = 100;

    uint32_t warm_duty = (total_duty * (uint32_t)warmth_pct + 50u) / 100u;
    uint32_t cool_duty = total_duty - warm_duty;

    s_total_duty = total_duty;
    s_warmth = warmth_pct;
    s_cool_duty = cool_duty;
    s_warm_duty = warm_duty;

    if (!s_inited || s_asleep)
        return;

    apply_channel_duty(FL_LEDC_CH_COOL, cool_duty);
    apply_channel_duty(FL_LEDC_CH_WARM, warm_duty);
}

void backlight_init(void)
{
    if (!s_lock)
        s_lock = xSemaphoreCreateMutex();

    gpio_hold_dis(PIN_FL_COOL);
    gpio_hold_dis(PIN_FL_WARM);

    ledc_timer_config_t timer_cfg = {
        .speed_mode      = FL_LEDC_MODE,
        .duty_resolution = FL_LEDC_RES,
        .timer_num       = FL_LEDC_TIMER,
        .freq_hz         = FL_LEDC_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    esp_err_t err = ledc_timer_config(&timer_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "LEDC timer init failed: %s", esp_err_to_name(err));
        return;
    }

    ledc_channel_config_t ch_cool = {
        .gpio_num   = PIN_FL_COOL,
        .speed_mode = FL_LEDC_MODE,
        .channel    = FL_LEDC_CH_COOL,
        .intr_type  = LEDC_INTR_DISABLE,
        .timer_sel  = FL_LEDC_TIMER,
        .duty       = 0,
        .hpoint     = 0,
    };
    ledc_channel_config_t ch_warm = {
        .gpio_num   = PIN_FL_WARM,
        .speed_mode = FL_LEDC_MODE,
        .channel    = FL_LEDC_CH_WARM,
        .intr_type  = LEDC_INTR_DISABLE,
        .timer_sel  = FL_LEDC_TIMER,
        .duty       = 0,
        .hpoint     = 0,
    };
    if (ledc_channel_config(&ch_cool) != ESP_OK ||
        ledc_channel_config(&ch_warm) != ESP_OK) {
        ESP_LOGE(TAG, "LEDC channel init failed");
        return;
    }

    ledc_stop(FL_LEDC_MODE, FL_LEDC_CH_COOL, 0);
    ledc_stop(FL_LEDC_MODE, FL_LEDC_CH_WARM, 0);
    s_inited = true;

    ESP_LOGI(TAG, "Frontlight ready (cool=GPIO%d warm=GPIO%d @ %d Hz, 11-bit)",
             PIN_FL_COOL, PIN_FL_WARM, FL_LEDC_FREQ_HZ);
}

void backlight_set_level(backlight_level_t level)
{
    if ((unsigned)level >= BACKLIGHT_LEVEL_COUNT)
        level = BACKLIGHT_OFF;
    lock_take();
    s_level = level;
    apply_duties_locked(k_level_total_duty[level], s_warmth);
    lock_give();
}

backlight_level_t backlight_get_level(void)
{
    lock_take();
    backlight_level_t level = s_level;
    lock_give();
    return level;
}

backlight_level_t backlight_cycle(void)
{
    lock_take();
    s_level = (backlight_level_t)((s_level + 1) % BACKLIGHT_LEVEL_COUNT);
    backlight_level_t level = s_level;
    apply_duties_locked(k_level_total_duty[level], s_warmth);
    lock_give();
    return level;
}

void backlight_set_raw(int brightness_pct, int warmth_pct)
{
    if (brightness_pct < 0)
        brightness_pct = 0;
    if (brightness_pct > 100)
        brightness_pct = 100;
    if (warmth_pct < 0)
        warmth_pct = 0;
    if (warmth_pct > 100)
        warmth_pct = 100;

    uint32_t total_duty = (uint32_t)((brightness_pct * (int)FL_LEDC_MAX_DUTY + 50) / 100);

    lock_take();
    if (brightness_pct == 0)
        s_level = BACKLIGHT_OFF;
    else if (brightness_pct <= 15)
        s_level = BACKLIGHT_LOW;
    else if (brightness_pct <= 55)
        s_level = BACKLIGHT_MEDIUM;
    else
        s_level = BACKLIGHT_HIGH;
    apply_duties_locked(total_duty, warmth_pct);
    lock_give();
}

void backlight_get_status(backlight_level_t *level, int *warmth_pct,
                          uint32_t *cool_duty, uint32_t *warm_duty)
{
    lock_take();
    if (level)      *level = s_level;
    if (warmth_pct) *warmth_pct = s_warmth;
    if (cool_duty)  *cool_duty = s_cool_duty;
    if (warm_duty)  *warm_duty = s_warm_duty;
    lock_give();
}

void backlight_sleep(void)
{
    lock_take();
    s_asleep = true;
    if (s_inited) {
        ledc_stop(FL_LEDC_MODE, FL_LEDC_CH_COOL, 0);
        ledc_stop(FL_LEDC_MODE, FL_LEDC_CH_WARM, 0);
        gpio_hold_en(PIN_FL_COOL);
        gpio_hold_en(PIN_FL_WARM);
    }
    lock_give();
}

void backlight_resume(void)
{
    lock_take();
    if (s_inited) {
        gpio_hold_dis(PIN_FL_COOL);
        gpio_hold_dis(PIN_FL_WARM);
    }
    s_asleep = false;
    apply_duties_locked(s_total_duty, s_warmth);
    lock_give();
}

void backlight_shutdown(void)
{
    lock_take();
    s_asleep = true;
    if (s_inited) {
        gpio_hold_dis(PIN_FL_COOL);
        gpio_hold_dis(PIN_FL_WARM);
        ledc_stop(FL_LEDC_MODE, FL_LEDC_CH_COOL, 0);
        ledc_stop(FL_LEDC_MODE, FL_LEDC_CH_WARM, 0);
    }
    gpio_reset_pin(PIN_FL_COOL);
    gpio_set_direction(PIN_FL_COOL, GPIO_MODE_OUTPUT);
    gpio_set_level(PIN_FL_COOL, 0);
    gpio_reset_pin(PIN_FL_WARM);
    gpio_set_direction(PIN_FL_WARM, GPIO_MODE_OUTPUT);
    gpio_set_level(PIN_FL_WARM, 0);
    lock_give();
}

#else /* !CONFIG_IDF_TARGET_ESP32S3 */

static backlight_level_t s_level = BACKLIGHT_OFF;
static int s_warmth = BACKLIGHT_WARMTH_NEUTRAL;

void backlight_init(void) {}

void backlight_set_level(backlight_level_t level)
{
    s_level = ((unsigned)level < BACKLIGHT_LEVEL_COUNT) ? level : BACKLIGHT_OFF;
}

backlight_level_t backlight_get_level(void)
{
    return s_level;
}

backlight_level_t backlight_cycle(void)
{
    s_level = (backlight_level_t)((s_level + 1) % BACKLIGHT_LEVEL_COUNT);
    return s_level;
}

void backlight_set_raw(int brightness_pct, int warmth_pct)
{
    (void)brightness_pct;
    s_warmth = warmth_pct;
}

void backlight_get_status(backlight_level_t *level, int *warmth_pct,
                          uint32_t *cool_duty, uint32_t *warm_duty)
{
    if (level)      *level = s_level;
    if (warmth_pct) *warmth_pct = s_warmth;
    if (cool_duty)  *cool_duty = 0;
    if (warm_duty)  *warm_duty = 0;
}

void backlight_sleep(void) {}
void backlight_resume(void) {}
void backlight_shutdown(void) {}

#endif
