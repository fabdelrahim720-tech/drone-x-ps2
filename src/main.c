#include "drone_sim.h"
#include <kernel.h>
#include <sifrpc.h>
#include <loadfile.h>
#include <debug.h>

void render_init(void);
void render_frame(const DroneState *d);

int main(void) {
    render_init();
    scr_printf("1. init_scr OK\n");

    SifInitRpc(0);
    scr_printf("2. SifInitRpc OK\n");

    int r1 = SifLoadModule("rom0:SIO2MAN", 0, NULL);
    int r2 = SifLoadModule("rom0:PADMAN", 0, NULL);
    scr_printf("3. MODULES: SIO=%d PAD=%d\n", r1, r2);

    pad_init_system();
    scr_printf("4. pad_init_system OK\n");

    DroneState drone;
    PadState pad;
    physics_reset(&drone);

    float dt = 1.0f / 60.0f;
    float t = 0.0f;

    while (1) {
        pad_poll(&pad);
        physics_handle_buttons(&drone, &pad);
        physics_step(&drone, &pad, dt, t);
        render_frame(&drone);
        t += dt;
    }
    return 0;
}
