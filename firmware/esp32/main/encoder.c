#include "encoder.h"

#include "config.h"

#include <math.h>

#include "driver/pcnt.h"
#include "esp_log.h"

/* ============================================================
   PCNT tabanlı kuadratür enkoder (x4)

   Her tekerlek için iki PCNT kanalı:
     - A kenarında, B seviyesine göre art/azalt
     - B kenarında, A seviyesine göre art/azalt
   Böylece 4 kenar sayılır (x4).

   Her encoder_update() çağrısında sayaç okunur ve SIFIRLANIR.
   Böylece 16-bit taşma ile uğraşmayız; hız = delta / dt.
   ============================================================ */

typedef struct {
    pcnt_unit_t unit;
    pcnt_channel_t ch_a;
    pcnt_channel_t ch_b;
    int gpio_a;
    int gpio_b;
    int invert;
    int64_t total;
    float speed;
} enc_t;

static enc_t ENC[2] = {
    { PCNT_UNIT_0, PCNT_CHANNEL_0, PCNT_CHANNEL_1,
      PIN_ENC_L_A, PIN_ENC_L_B, ENCODER_L_INVERT, 0, 0.0f },
    { PCNT_UNIT_1, PCNT_CHANNEL_0, PCNT_CHANNEL_1,
      PIN_ENC_R_A, PIN_ENC_R_B, ENCODER_R_INVERT, 0, 0.0f },
};

/* Teşhis: her tekerin A kanalının sadece YÜKSELEN kenarlarını sayan ikinci
 * (ayrı) PCNT birimleri. Ana kuadratür sayacına/ PID'e etkisi yoktur. */
typedef struct {
    pcnt_unit_t unit;
    pcnt_channel_t ch;
    int gpio_a;
    int ok;
    int64_t total;
} enc_diag_t;

static enc_diag_t DIAG[2] = {
    { PCNT_UNIT_2, PCNT_CHANNEL_0, PIN_ENC_L_A, 0, 0 },
    { PCNT_UNIT_3, PCNT_CHANNEL_0, PIN_ENC_R_A, 0, 0 },
};

static void diag_setup(enc_diag_t *d)
{
    pcnt_config_t cfg = {
        .pulse_gpio_num = d->gpio_a,
        .ctrl_gpio_num = PCNT_PIN_NOT_USED,
        .lctrl_mode = PCNT_MODE_KEEP,
        .hctrl_mode = PCNT_MODE_KEEP,
        .pos_mode = PCNT_COUNT_INC,   /* yükselen kenar: +1 */
        .neg_mode = PCNT_COUNT_DIS,   /* düşen kenar: sayma */
        .counter_h_lim = 30000,
        .counter_l_lim = -30000,
        .unit = d->unit,
        .channel = d->ch,
    };
    if (pcnt_unit_config(&cfg) != ESP_OK) {
        d->ok = 0;
        return;
    }
    pcnt_set_filter_value(d->unit, 1000);
    pcnt_filter_enable(d->unit);
    pcnt_counter_pause(d->unit);
    pcnt_counter_clear(d->unit);
    pcnt_counter_resume(d->unit);
    d->ok = 1;
}

static void enc_setup(enc_t *e)
{
    pcnt_config_t cfg = {
        .pulse_gpio_num = e->gpio_a,
        .ctrl_gpio_num = e->gpio_b,
        .lctrl_mode = PCNT_MODE_REVERSE,
        .hctrl_mode = PCNT_MODE_KEEP,
        .pos_mode = PCNT_COUNT_INC,
        .neg_mode = PCNT_COUNT_DEC,
        .counter_h_lim = 30000,
        .counter_l_lim = -30000,
        .unit = e->unit,
        .channel = e->ch_a,
    };
    ESP_ERROR_CHECK(pcnt_unit_config(&cfg));

    cfg.pulse_gpio_num = e->gpio_b;
    cfg.ctrl_gpio_num = e->gpio_a;
    cfg.pos_mode = PCNT_COUNT_DEC;
    cfg.neg_mode = PCNT_COUNT_INC;
    cfg.channel = e->ch_b;
    ESP_ERROR_CHECK(pcnt_unit_config(&cfg));

    /* 1 µs glitch filtresi (APB 80 MHz -> 1000 cycle = 12.5 µs) */
    pcnt_set_filter_value(e->unit, 1000);
    pcnt_filter_enable(e->unit);

    pcnt_counter_pause(e->unit);
    pcnt_counter_clear(e->unit);
    pcnt_counter_resume(e->unit);
}

void encoder_init(void)
{
    for (int i = 0; i < 2; i++) {
        enc_setup(&ENC[i]);
        diag_setup(&DIAG[i]);
    }
    ESP_LOGI("encoder", "PCNT hazir (x4), CPR=%.0f, A-rise=%d/%d",
             ENCODER_COUNTS_PER_REV, DIAG[0].ok, DIAG[1].ok);
}

void encoder_update(float dt)
{
    if (dt <= 0.0f) {
        return;
    }

    for (int i = 0; i < 2; i++) {
        enc_t *e = &ENC[i];
        int16_t raw = 0;

        pcnt_get_counter_value(e->unit, &raw);
        pcnt_counter_clear(e->unit);

        const int32_t delta = (int32_t)raw * e->invert;
        e->total += delta;

        const float rev = (float)delta / ENCODER_COUNTS_PER_REV;
        const float dist_m = rev * 2.0f * (float)M_PI * WHEEL_RADIUS_M;
        e->speed = dist_m / dt;

        /* A kanalı yükselen kenar teşhis sayacı (mutlak). */
        enc_diag_t *d = &DIAG[i];
        if (d->ok) {
            int16_t draw = 0;
            pcnt_get_counter_value(d->unit, &draw);
            pcnt_counter_clear(d->unit);
            if (draw > 0) {
                d->total += draw;
            }
        }
    }
}

float encoder_get_speed_mps(int wheel)
{
    if (wheel < 0 || wheel > 1) {
        return 0.0f;
    }
    return ENC[wheel].speed;
}

int64_t encoder_get_count(int wheel)
{
    if (wheel < 0 || wheel > 1) {
        return 0;
    }
    return ENC[wheel].total;
}

int64_t encoder_get_a_rising(int wheel)
{
    if (wheel < 0 || wheel > 1 || !DIAG[wheel].ok) {
        return -1;
    }
    return DIAG[wheel].total;
}
