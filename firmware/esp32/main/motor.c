#include "motor.h"

#include "config.h"

#include <math.h>

#include "driver/ledc.h"
#include "esp_log.h"

static const char *TAG = "motor";

typedef struct {
    int pin_rpwm;
    int pin_lpwm;
    ledc_channel_t ch_r;
    ledc_channel_t ch_l;
} motor_t;

static const motor_t MOTORS[2] = {
    { PIN_MOTOR_L_RPWM, PIN_MOTOR_L_LPWM, LEDC_CHANNEL_0, LEDC_CHANNEL_1 },
    { PIN_MOTOR_R_RPWM, PIN_MOTOR_R_LPWM, LEDC_CHANNEL_2, LEDC_CHANNEL_3 },
};

static void set_channel(ledc_channel_t ch, int pin, float duty)
{
    uint32_t max_duty = (1u << PWM_RESOLUTION_BITS) - 1u;
    uint32_t d = (uint32_t)(duty * (float)max_duty);
    if (d > max_duty) {
        d = max_duty;
    }
    ledc_set_duty(LEDC_LOW_SPEED_MODE, ch, d);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, ch);
    (void)pin;
}

void motor_init(void)
{
    ledc_timer_config_t timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = PWM_RESOLUTION_BITS,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = PWM_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer));

    for (int i = 0; i < 2; i++) {
        ledc_channel_config_t cfg = {
            .gpio_num = MOTORS[i].pin_rpwm,
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel = MOTORS[i].ch_r,
            .timer_sel = LEDC_TIMER_0,
            .duty = 0,
            .hpoint = 0,
        };
        ESP_ERROR_CHECK(ledc_channel_config(&cfg));

        cfg.gpio_num = MOTORS[i].pin_lpwm;
        cfg.channel = MOTORS[i].ch_l;
        ESP_ERROR_CHECK(ledc_channel_config(&cfg));
    }

    motor_stop_all();
    ESP_LOGI(TAG, "motor katmani hazir (20 kHz, %d bit)", PWM_RESOLUTION_BITS);
}

void motor_set_duty(int idx, float duty)
{
    if (idx < 0 || idx > 1) {
        return;
    }

    /* Yön düzeltmesi: motor ters bağlıysa config'ten -1. */
    duty *= (idx == 0) ? (float)MOTOR_L_INVERT : (float)MOTOR_R_INVERT;
    /* Olu bolge: MOTOR_MIN_DUTY altindaki komut motoru hareket ettirmedigi
       halde isitir; 0'a cekilir. PID integrali komutu tabanin ustune
       tasidiginda hareket kendiliginden baslar (stickness kirilir).
       Ayrica alt siniri +0.05 yapmak robota DURMAK/GERI GITMEK imkani
       vermezdi; o yuzden simetrik aralik + taban burada ele alinir. */
    if (fabsf(duty) < MOTOR_MIN_DUTY) {
        duty = 0.0f;
    } else if (duty > PWM_MAX_DUTY) {
        duty = PWM_MAX_DUTY;
    } else if (duty < -PWM_MAX_DUTY) {
        duty = -PWM_MAX_DUTY;
    }

    const motor_t *m = &MOTORS[idx];
    if (duty >= 0.0f) {
        set_channel(m->ch_r, m->pin_rpwm, duty);
        set_channel(m->ch_l, m->pin_lpwm, 0.0f);
    } else {
        set_channel(m->ch_r, m->pin_rpwm, 0.0f);
        set_channel(m->ch_l, m->pin_lpwm, -duty);
    }
}

void motor_stop_all(void)
{
    for (int i = 0; i < 2; i++) {
        set_channel(MOTORS[i].ch_r, MOTORS[i].pin_rpwm, 0.0f);
        set_channel(MOTORS[i].ch_l, MOTORS[i].pin_lpwm, 0.0f);
    }
}
