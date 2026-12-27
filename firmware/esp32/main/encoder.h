#pragma once

#include <stdint.h>

/* Enkoder katmanı — her tekerlek için kuadratür sayım.
 *
 * TASARIM KARARI: ISR yerine PCNT donanım sayacı kullanılır.
 * ISR ile 4 kanal okumak ESP32'de kaçak sayım üretir; PCNT kuadratürü
 * donanımda çözer.
 */

void encoder_init(void);

/* Kontrol döngüsünde her periyotta çağrılır: sayım farkından hız hesaplar. */
void encoder_update(float dt);

/* Tekerlek çevresel hızı (m/s). wheel: 0 = sol, 1 = sağ. */
float encoder_get_speed_mps(int wheel);

/* Ham sayım değeri (teşhis için). */
int64_t encoder_get_count(int wheel);

/* A kanalının yalnızca yükselen kenar sayısı (mutlak, yönsüz; teşhis).
 * 1 motor turu = 11, 1 teker turu = 209 beklenir. */
int64_t encoder_get_a_rising(int wheel);
