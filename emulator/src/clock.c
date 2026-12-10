#include <stdlib.h>
#include "include/vme.h"
#include <stdio.h>
#include <string.h>
static uint64_t last;   /* machine time at the previous clock_tick() */

/* about 2 s of machine time (two beats to the microsecond).  CHOPSUPE re-arms its one-second IT wait after EVERY interrupt, so
 * a GDC tick faster than that starves its ITIMER (AUTO SLOAD is counted in ITIMER expiries) for ever. */
#define CLOCK_DEFAULT_PERIOD_BEATS 4000000ULL

void clock_init(system_t *sys) {
    sys->clock_load = CLOCK_DEFAULT_PERIOD_BEATS;
    sys->clock_counter = sys->clock_load;
    last = sys->master_beats;
    sys->clock_enabled = true;
    printf("[CLOCK] Interval Timer initialized, period=%llu beats\n", (unsigned long long)sys->clock_load);
}

/* THE GDC INTERVAL TIMER IS A PERIPHERAL EVENT, NOT THE CPU'S INTERVAL TIMER.
 *
 * CHOPSUPE programs it as `P_DEST=X'A0001'; ! interval timer; P_P1=GDC DEST!6;
 * P_P2=TICK INTERVAL` (gdc03s.imp:415, gpc40s.imp:1177).  Its tick is consumed
 * by the GDC's `ACT(6): ! clocktick` (gdc03s.imp:475), the device-timeout scan
 * that does `DEV_SECS SINCE=DEV_SECS SINCE+TICK INTERVAL` -- a device
 * operation, i.e. a peripheral event.  CHOPSUPE therefore runs with the CPU's
 * class-6 interval-timer mask SET and only ever clears the peripheral one:
 * `*LSS_X'826'` / `! allow synch. & peripheral interrupts` (chop22bs.imp:1266).
 *
 * So the periodic source is delivered twice over, in the two classes the
 * machine really has:
 *   - class 6, INT_PRIO_TIMER: the CPU's own interval timer (IT register), which
 *     this guest masks while it is serving;
 *   - class 4, INT_PRIO_DISC_DMA: the GDC interval timer, raised on the trunk of
 *     every configured GPC in the SAC's peripheral form, which is what the
 *     class-4 stub IST4I reads (chop22bs.imp:1344: `*LB_X'44000000'; *ADB_I`).
 * See ORDER-CODE.md, "The GDC interval timer: why class 4". */
static void clock_gdc_tick(system_t *sys) {
    if (((sys->ocp_characteristics >> IMGLINE_INFRA_SHIFT) & 0xFFu) == 0x01u) return;   /* an S series has no GPCs: its GDC is ticked by the class-6 interval timer, and a class-4 interrupt with no DCU word is a surprise */
    for (int i = 0; i < sys->device_layout.num_controllers && i < MAX_CONTROLLERS; i++) {
        const controller_info_t *c = &sys->device_layout.controllers[i];
        if (strcmp(c->type, "gpc") != 0) continue;
        cpu_raise_peripheral_irq(sys, c->port, c->trunk);
    }
}

void clock_tick(system_t *sys) {
    if (!sys->clock_enabled) return;
    /* the period is in beats: charge the machine time that has passed since the last call (at least one) */
    uint64_t d = sys->master_beats > last ? sys->master_beats - last : 1u;
    last = sys->master_beats;
    if (sys->clock_counter < d) {
        sys->clock_counter = sys->clock_load;
        /* class 6 is the CPU's own interval timer (cpu_it_poll); the shared clock raises it only on request */
        if (getenv("VME_CLOCK_CLASS6")) cpu_raise_interrupt(sys, INT_PRIO_TIMER);
        clock_gdc_tick(sys);
        return;
    }
    sys->clock_counter -= d;
}

void clock_set_period(system_t *sys, uint64_t beats) {
    if (beats == 0) beats = 1;
    sys->clock_load = beats;
    sys->clock_counter = beats;
    last = sys->master_beats;
}

void clock_enable(system_t *sys, bool en) {
    sys->clock_enabled = en;
}
