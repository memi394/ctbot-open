#pragma once

/* Motor katmanı — BTS7960 (R_PWM / L_PWM girişleri).
 *
 * BTS7960'da yön, "DIR" piniyle değil iki PWM girişiyle verilir:
 *   ileri  : R_PWM = duty, L_PWM = 0
 *   geri   : R_PWM = 0,    L_PWM = duty
 *   dur    : ikisi de 0
 * R_EN / L_EN pinleri 3V3'e bağlı (donanımda) kabul edilir.
 *
 * TASARIM NOTU: Açılışta pinler floating kalıp motorun sıçramaması için
 * motor_init() PWM'leri sıfırla başlatır; ayrıca watchdog devreye girene
 * kadar duty daima 0'dır.
 */

void motor_init(void);

/* idx: 0 = sol, 1 = sağ. duty: -1.0 .. +1.0 (negatif = geri). */
void motor_set_duty(int idx, float duty);

/* Acil durdurma: tüm PWM'leri 0 yapar. */
void motor_stop_all(void);
