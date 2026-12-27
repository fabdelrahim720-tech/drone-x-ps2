#ifndef DRONE_SIM_H
#define DRONE_SIM_H

#include <stdint.h>

typedef struct {
    float lx, ly;      // العصا اليسرى (-1..1): الدوران / الارتفاع
    float rx, ry;      // العصا اليمنى (-1..1): الجانبي / الأمام-الخلف
    uint16_t btns;     // حالة الأزرار الحالية
    uint16_t pressed;  // أزرار ضُغطت في هذا الفريم
} PadState;

typedef struct {
    float x, y, z;
    float vx, vy, vz;
    float yaw, pitch, roll;
    float wy, wp, wr;
    float thrust;
    float battery;
    float motor[4];
    int armed;
    int crashed;
    int mode;       // 0: GPS, 1: Sport, 2: ATTI, 3: Manual
    int cam_mode;   // 0: Chase, 1: FPV, 2: Pilot, 3: Top
    int turbo;
    int wind;
    int ring_idx;
    float race_time;
    int race_on;
    float cargo_kg;
    int cargo_dropped;
    char auto_cmd[8];
} DroneState;

void pad_init_system(void);
void pad_poll(PadState *out);

void physics_reset(DroneState *d);
void physics_handle_buttons(DroneState *d, const PadState *pad);
void physics_step(DroneState *d, const PadState *pad, float dt, float time_sec);

#endif
