#include "drone_sim.h"
#include <kernel.h>
#include <sifrpc.h>
#include <iopcontrol.h>
#include <loadfile.h>

void render_init(void);
void render_frame(const DroneState *d);

int main(void) {
    SifInitRpc(0);
    SifLoadModule("rom0:SIO2MAN", 0, NULL);
    SifLoadModule("rom0:PADMAN", 0, NULL);

    pad_init_system();
    render_init();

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
