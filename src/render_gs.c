#include "drone_sim.h"
#include <stdio.h>
#include <debug.h>

void render_init(void) {
    init_scr();
    scr_clear();
}

void render_frame(const DroneState *d) {
    scr_setXY(0, 0);
    scr_printf("========================================\n");
    scr_printf("          DRONE X SIMULATOR (PS2)       \n");
    scr_printf("========================================\n\n");
    scr_printf("Status  : %s\n", d->crashed ? "CRASHED (Press START)" : (d->armed ? "ARMED" : "DISARMED"));
    scr_printf("Mode    : %d | Cam: %d | Turbo: %s\n", d->mode, d->cam_mode, d->turbo ? "ON" : "OFF");
    scr_printf("Pos (m) : X=%.2f  Y=%.2f  Z=%.2f\n", d->x, d->y, d->z);
    scr_printf("Speed   : VX=%.2f VY=%.2f VZ=%.2f\n", d->vx, d->vy, d->vz);
    scr_printf("Angles  : Yaw=%.2f Pitch=%.2f Roll=%.2f\n", d->yaw, d->pitch, d->roll);
    scr_printf("Battery : %.1f%%\n", d->battery);
    scr_printf("Motors  : M1=%.2f M2=%.2f M3=%.2f M4=%.2f\n\n", d->motor[0], d->motor[1], d->motor[2], d->motor[3]);
    scr_printf("----------------------------------------\n");
    scr_printf("L-Stick: Throttle/Yaw | R-Stick: Move\n");
    scr_printf("X: Arm/Takeoff | L1: Land | O: RTH\n");
    scr_printf("[] : Mode | /\\ : Cam | R1: Turbo | START: Reset\n");
}
