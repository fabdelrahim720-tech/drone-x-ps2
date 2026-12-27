#include "drone_sim.h"
#include <libpad.h>
#include <math.h>
#include <string.h>

static float clampf(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static float expo_axis(float x) {
    return x * (0.5f + 0.5f * x * x);
}

void physics_reset(DroneState *d) {
    memset(d, 0, sizeof(*d));
    d->y = 0.2f;
    d->battery = 100.0f;
    d->thrust = 9.8f;
    d->cargo_kg = 0.5f;
}

void physics_handle_buttons(DroneState *d, const PadState *pad) {
    uint16_t p = pad->pressed;

    // Cross: تشغيل/إيقاف المحركات أو إقلاع سريع إذا كانت متوقفة
    if (p & PAD_CROSS) {
        if (!d->crashed && d->battery > 0.0f) {
            if (!d->armed) {
                d->armed = 1;
                strcpy(d->auto_cmd, "to");
            } else if (d->y <= 0.5f) {
                d->armed = 0;
                d->auto_cmd[0] = '\0';
            }
        }
    }

    // Circle: العودة للمنزل (RTH)
    if (p & PAD_CIRCLE) {
        if (d->armed && !d->crashed) strcpy(d->auto_cmd, "rth");
    }

    // Triangle: تبديل الكاميرا
    if (p & PAD_TRIANGLE) {
        d->cam_mode = (d->cam_mode + 1) % 4;
    }

    // Square: تبديل وضع الطيران (GPS / Sport / ATTI / Manual)
    if (p & PAD_SQUARE) {
        d->mode = (d->mode + 1) % 4;
    }

    // R1: توربو
    if (p & PAD_R1) {
        d->turbo = !d->turbo;
    }

    // L1: هبوط تلقائي
    if (p & PAD_L1) {
        if (d->armed && !d->crashed) strcpy(d->auto_cmd, "land");
    }

    // R2: إفلات الطرد في طور التوصيل
    if (p & PAD_R2) {
        d->cargo_dropped = 1;
    }

    // START: إعادة الضبط
    if (p & PAD_START) {
        physics_reset(d);
    }
}

void physics_step(DroneState *d, const PadState *pad, float dt, float time_sec) {
    float th = clampf(pad->ly, -1.0f, 1.0f);
    float yw = expo_axis(clampf(pad->lx, -1.0f, 1.0f)) * 0.85f;
    float f  = expo_axis(clampf(pad->ry, -1.0f, 1.0f)) * 0.85f;
    float r  = expo_axis(clampf(pad->rx, -1.0f, 1.0f)) * 0.85f;

    float s = sinf(d->yaw), c = cosf(d->yaw);
    float mf = 1.0f + d->cargo_kg * 0.5f;
    float vy = th * (d->turbo ? 11.0f : (d->mode == 1 ? 7.0f : 4.0f)) / mf;

    if (strcmp(d->auto_cmd, "to") == 0) {
        f = r = yw = 0.0f;
        vy = clampf((3.0f - d->y) * 1.5f, -2.0f, 2.5f);
        if (fabsf(d->y - 3.0f) < 0.12f) d->auto_cmd[0] = '\0';
    } else if (strcmp(d->auto_cmd, "land") == 0) {
        f = r = yw = 0.0f;
        vy = d->y > 2.0f ? -2.0f : -0.7f;
    } else if (strcmp(d->auto_cmd, "rth") == 0) {
        float dist = hypotf(d->x, d->z);
        f = r = yw = 0.0f;
        if (dist > 0.35f) {
            vy = clampf(15.0f - d->y, -2.0f, 4.0f);
            if (d->y > 13.0f) {
                float sp = dist < 8.0f ? dist : 8.0f;
                float ax_r = (-d->x / dist) * sp - d->vx;
                float az_r = (-d->z / dist) * sp - d->vz;
                f = clampf((-ax_r * s - az_r * c) / 4.0f, -1.0f, 1.0f);
                r = clampf((ax_r * c - az_r * s) / 4.0f, -1.0f, 1.0f);
            }
        } else {
            strcpy(d->auto_cmd, "land");
        }
    }

    float tp = 0.0f, tr = 0.0f, ax = 0.0f, az = 0.0f, ay = 0.0f;
    if (d->armed) {
        float max_tilt = d->turbo ? 0.85f : (d->mode == 1 ? 0.65f : 0.42f);
        float speed = sqrtf(d->vx * d->vx + d->vz * d->vz);
        float drag = 0.15f + 0.012f * speed;
        float lim = 9.8f * tanf(max_tilt);

        d->wy += (-yw * (d->turbo ? 3.0f : 2.3f) - d->wy) * clampf(dt * 5.0f, 0.0f, 1.0f);
        d->yaw += d->wy * dt;

        if (d->mode < 2 || d->auto_cmd[0] != '\0') {
            float sp = (d->turbo ? 25.0f : (d->mode == 1 ? 17.0f : 9.0f)) / mf;
            float wx = (-s * f + c * r) * sp;
            float wz = (-c * f - s * r) * sp;
            float cx = clampf((wx - d->vx) * 1.8f + d->vx * drag + d->wy * wz, -lim, lim);
            float cz = clampf((wz - d->vz) * 1.8f + d->vz * drag - d->wy * wx, -lim, lim);
            tp = clampf(atanf((-cx * s - cz * c) / 9.8f), -max_tilt, max_tilt);
            tr = clampf(atanf((cx * c - cz * s) / 9.8f), -max_tilt, max_tilt);
        } else {
            tp = f * max_tilt;
            tr = clampf(r * max_tilt + atanf(-d->wy * (-s * d->vx - c * d->vz) / 9.81f), -max_tilt, max_tilt);
        }

        if (d->y < 0.25f) tp = tr = 0.0f;

        int manual = (d->mode == 3 && d->auto_cmd[0] == '\0');
        float target_T = manual ? 9.8f * (1.0f + th * (th > 0.0f && d->turbo ? 1.5f : 1.0f)) : 9.8f;
        d->thrust += (target_T - d->thrust) * clampf(dt * 9.0f, 0.0f, 1.0f);

        float af = manual ? d->thrust * sinf(d->pitch) : 9.8f * tanf(d->pitch);
        float ar = manual ? d->thrust * sinf(d->roll)  : 9.8f * tanf(d->roll);
        ax = -s * af + c * ar - d->vx * drag;
        az = -c * af - s * ar - d->vz * drag;

        float target_ay = manual
            ? (d->thrust * cosf(d->pitch) * cosf(d->roll) / mf - 9.8f - d->vy * (0.5f + drag))
            : clampf((vy - d->vy) * 3.0f, -8.0f, 10.0f / mf);
        ay = target_ay;

        if (d->wind) {
            float gust = 2.0f + sinf(time_sec * 0.7f) * 1.5f + sinf(time_sec * 2.3f);
            float scale = d->mode < 2 ? 0.4f : 1.0f;
            ax += gust * scale;
            az += gust * 0.4f * scale;
        }
    } else {
        ay = -9.8f;
        ax = -d->vx * 0.4f;
        az = -d->vz * 0.4f;
    }

    d->wp += ((tp - d->pitch) * 60.0f / (mf * mf) - d->wp * 11.0f / mf) * dt;
    d->pitch += d->wp * dt;
    d->wr += ((tr - d->roll)  * 60.0f / (mf * mf) - d->wr * 11.0f / mf) * dt;
    d->roll += d->wr * dt;

    d->vx += ax * dt;
    d->vy += ay * dt;
    d->vz += az * dt;

    d->x += d->vx * dt;
    d->y += d->vy * dt;
    d->z += d->vz * dt;

    if (d->y <= 0.2f) {
        if (!d->crashed && (d->vy < -4.5f || hypotf(d->x, d->z) > 5.0f)) {
            d->crashed = 1;
            d->armed = 0;
            d->auto_cmd[0] = '\0';
        }
        d->y = 0.2f;
        if (d->vy < 0.0f) d->vy = 0.0f;
        float fr = powf(0.9f, dt * 60.0f);
        d->vx *= fr;
        d->vz *= fr;
        if (strcmp(d->auto_cmd, "land") == 0) {
            d->armed = 0;
            d->auto_cmd[0] = '\0';
        }
    }

    // شحن البطارية عند الهبوط على منصة الشحن (-11, 5)
    if (!d->armed && !d->crashed && d->y < 0.25f && hypotf(d->x + 11.0f, d->z - 5.0f) < 2.0f) {
        d->battery += dt * 10.0f;
        if (d->battery > 100.0f) d->battery = 100.0f;
    }

    float base = d->armed ? (d->y <= 0.21f && ay <= 0.0f ? 0.2f : clampf(0.5f + ay * 0.035f + d->cargo_kg * 0.14f, 0.15f, 0.95f)) : 0.0f;
    float P = tp * 0.3f, R = tr * 0.3f, Y = d->armed ? yw * 0.08f : 0.0f;
    float targets[4] = { base - P + R + Y, base - P - R - Y, base + P + R - Y, base + P - R + Y };
    float avg = 0.0f;
    for (int i = 0; i < 4; i++) {
        float t_m = d->armed ? clampf(targets[i] + (d->turbo ? 0.2f : 0.0f), 0.1f, 1.0f) : 0.0f;
        d->motor[i] += (t_m - d->motor[i]) * clampf(dt * 14.0f, 0.0f, 1.0f);
        avg += d->motor[i];
    }
    avg *= 0.25f;

    if (d->armed) {
        d->battery -= avg * dt * mf * (d->turbo ? 0.9f : 0.45f);
        if (d->battery <= 0.0f) {
            d->battery = 0.0f;
            strcpy(d->auto_cmd, "land");
        }
    }
    if (d->race_on) d->race_time += dt;
}
