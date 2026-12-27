#include <tamtypes.h>
#include <kernel.h>
#include <debug.h>

int main(void) {
    init_scr();
    scr_clear();
    scr_setXY(0, 0);
    scr_printf("========================================\n");
    scr_printf("            AL-SALAM ALAYKUM            \n");
    scr_printf("========================================\n\n");
    scr_printf("ELF boot test OK!\n");

    while (1) {
        SleepThread();
    }
    return 0;
}
