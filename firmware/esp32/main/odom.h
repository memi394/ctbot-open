#pragma once

typedef struct {
    float x;    /* m */
    float y;    /* m */
    float yaw;  /* rad */
    float v;    /* m/s (gövde) */
    float w;    /* rad/s (gövde) */
} odom_t;

void odom_reset(odom_t *o);

/* Tekerlek hızlarından gövde hızı ve konum güncellemesi.
   v_l, v_r: sol/sağ tekerlek çevresel hızları (m/s)
   dt: saniye */
void odom_update(odom_t *o, float v_l, float v_r, float dt);

/* Dif drive ters kinematik: gövde komutundan tekerlek hızları. */
void diff_drive_inverse(float v, float w, float *v_l, float *v_r);
