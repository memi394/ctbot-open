#include "odom.h"

#include <math.h>

#include "config.h"

void odom_reset(odom_t *o)
{
    o->x = 0.0f;
    o->y = 0.0f;
    o->yaw = 0.0f;
    o->v = 0.0f;
    o->w = 0.0f;
}

/* ------------------------------------------------------------
   Diferansiyel sürüş kinematiği

   İleri:  v   = (v_r + v_l) / 2
           w   = (v_r - v_l) / b
   Ters :  v_l = v - w*b/2
           v_r = v + w*b/2

   Konum entegrasyonu orta-nokta yöntemiyle yapılır; düşük hızda
   Euler'e göre daha az hata biriktirir.
   ------------------------------------------------------------ */

void odom_update(odom_t *o, float v_l, float v_r, float dt)
{
    o->v = 0.5f * (v_l + v_r);
    o->w = (v_r - v_l) / WHEEL_SEPARATION_M;

    const float dtheta = o->w * dt;
    const float theta_mid = o->yaw + 0.5f * dtheta;

    o->x += o->v * cosf(theta_mid) * dt;
    o->y += o->v * sinf(theta_mid) * dt;
    o->yaw += dtheta;

    /* yaw'ı [-pi, pi] aralığına sar */
    while (o->yaw > (float)M_PI) {
        o->yaw -= 2.0f * (float)M_PI;
    }
    while (o->yaw < -(float)M_PI) {
        o->yaw += 2.0f * (float)M_PI;
    }
}

void diff_drive_inverse(float v, float w, float *v_l, float *v_r)
{
    *v_l = v - 0.5f * w * WHEEL_SEPARATION_M;
    *v_r = v + 0.5f * w * WHEEL_SEPARATION_M;
}
