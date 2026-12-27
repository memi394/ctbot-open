#pragma once

/* ============================================================
   CTBOT firmware sabitleri
   Donanım ölçüleri geldikçe TODO'lar doldurulacak.
   ============================================================ */

/* ---- Mekanik (montaj CAD'inden ölçüldü, 2026-11-18) ---- */
#define WHEEL_RADIUS_M         0.04235f   /* Ø84.7 mm */
#define WHEEL_SEPARATION_M     0.275f     /* teker merkezleri arası (ölçülen 275 mm) */
#define ENCODER_COUNTS_PER_REV  836.0f    /* 11 PPR x 4 (kuadratür) x 19 (1:19) */

/* ---- Motor / sürücü (BTS7960) ---- */
#define PWM_FREQ_HZ            20000      /* duyulabilir ıslık yok */
#define PWM_RESOLUTION_BITS    LEDC_TIMER_10_BIT
#define PWM_MAX_DUTY           0.60f      /* yazılım hız tavanı (dolu pil marjı) */
#define MOTOR_MIN_DUTY         0.05f      /* TODO: kalibrasyonla ölçülecek (stiction) */

/* Yön düzeltmeleri: motor ters bağlanırsa 1 → -1 */
#define MOTOR_L_INVERT         -1
#define MOTOR_R_INVERT         1
#define ENCODER_L_INVERT       1
#define ENCODER_R_INVERT       -1

/* ---- Kontrol döngüsü ---- */
#define CONTROL_LOOP_HZ        50
#define CONTROL_LOOP_PERIOD_MS (1000 / CONTROL_LOOP_HZ)
#define CMD_VEL_TIMEOUT_MS     500        /* watchdog: komut gelmezse dur */

/* ---- PID başlangıç kazançları (TODO: kalibrasyonda ayarlanacak) ---- */
#define PID_KP                 0.9f
#define PID_KI                 2.0f
#define PID_KD                 0.0f

/* ---- Güvenlik limitleri ---- */
#define MAX_LINEAR_VEL         0.45f      /* m/s */
#define MAX_ANGULAR_VEL        1.2f       /* rad/s */

/* ---- Pin haritası (TODO: lehimlemeden önce netleştir) ----
   BTS7960: her motor için R_PWM + L_PWM (yön bu ikisiyle verilir),
            R_EN/L_EN donanımda VCC (5V) seviyesine bağlanacak.
   Enkoder : PCNT birimi (4 kanal, kuadratür donanım sayacı)
   I2C     : MPU6050 (SDA/SCL)
   ADC     : pil gerilimi bölücü (33k + 10k + 100nF)
*/
#define PIN_MOTOR_L_RPWM       25
#define PIN_MOTOR_L_LPWM       26
#define PIN_MOTOR_R_RPWM       27
#define PIN_MOTOR_R_LPWM       14

#define PIN_ENC_L_A            34
#define PIN_ENC_L_B            35
#define PIN_ENC_R_A            32
#define PIN_ENC_R_B            33

#define PIN_I2C_SDA            21
#define PIN_I2C_SCL            22
#define PIN_BATTERY_ADC        36

/* 3S LiPo (hücre 3.4–4.2 V) — yaklaşık şarj yüzdesi için */
#define BATTERY_FULL_V         12.6f
#define BATTERY_EMPTY_V        10.2f
#define BATTERY_PRESENT_MIN_V  5.0f
