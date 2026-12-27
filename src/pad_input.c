#include "drone_sim.h"
#include <kernel.h>
#include <libpad.h>
#include <string.h>

static char pad_buf[256] __attribute__((aligned(64)));
static int pad_port = 0;
static int pad_slot = 0;
static uint16_t prev_btns = 0;

static float norm_stick(uint8_t raw) {
    float v = ((float)raw - 127.5f) / 127.5f;
    if (v > -0.08f && v < 0.08f) return 0.0f;
    if (v > 1.0f) v = 1.0f;
    if (v < -1.0f) v = -1.0f;
    return v;
}

void pad_init_system(void) {
    padInit(0);
    padPortOpen(pad_port, pad_slot, pad_buf);
}

void pad_poll(PadState *out) {
    struct padButtonStatus st;
    int state = padGetState(pad_port, pad_slot);
    memset(out, 0, sizeof(*out));

    if (state != PAD_STATE_STABLE && state != PAD_STATE_FINDCTP1) {
        return;
    }

    if (padRead(pad_port, pad_slot, &st) != 0) {
        uint16_t btns = (uint16_t)(~st.btns);
        out->btns = btns;
        out->pressed = (uint16_t)(btns & (uint16_t)(~prev_btns));
        prev_btns = btns;

        // في DualShock 2: ljoy_h/v و rjoy_h/v قيم من 0 إلى 255
        out->lx = norm_stick(st.ljoy_h);
        out->ly = -norm_stick(st.ljoy_v); // للأعلى قيمة موجبة
        out->rx = norm_stick(st.rjoy_h);
        out->ry = -norm_stick(st.rjoy_v); // للأعلى قيمة موجبة
    }
}
