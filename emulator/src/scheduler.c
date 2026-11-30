#include "include/vme.h"
#include <stdio.h>
#include <stdlib.h>

void scheduler_init(system_t *sys) {
    sys->event_queue = NULL;
    printf("[SCHED] Event scheduler initialized\n");
}

void scheduler_schedule(system_t *sys, uint64_t delay, int type, uint32_t addr) {
    scheduler_event_t *ev = malloc(sizeof(*ev));
    if (!ev) return;
    if (delay > UINT64_MAX - sys->master_beats) delay = UINT64_MAX - sys->master_beats;
    ev->target_beat = sys->master_beats + delay;
    ev->type = type;
    ev->addr = addr;
    ev->next = NULL;
    if (!sys->event_queue || sys->event_queue->target_beat > ev->target_beat) {
        ev->next = sys->event_queue;
        sys->event_queue = ev;
        return;
    }
    scheduler_event_t *c = sys->event_queue;
    while (c->next && c->next->target_beat <= ev->target_beat) c = c->next;
    ev->next = c->next;
    c->next = ev;
}

void scheduler_process(system_t *sys) {
    while (sys->event_queue && sys->event_queue->target_beat <= sys->master_beats) {
        scheduler_event_t *ev = sys->event_queue;
        sys->event_queue = sys->event_queue->next;
        switch (ev->type) {
            case 0:
                printf("  [EVENT @%lu] SMAC DMA Complete\n", sys->master_beats);
                cpu_raise_interrupt(sys, INT_PRIO_DISC_DMA);
                break;
            case 1:
                printf("  [EVENT @%lu] DCU Seek Complete\n", sys->master_beats);
                sys->dcu2.status |= DCU_SSR_SEEK_C;
                cpu_raise_interrupt(sys, INT_PRIO_DISC_DMA);
                break;
            case 2:
                printf("  [EVENT @%lu] GPC Serial RX/TX Event\n", sys->master_beats);
                cpu_raise_interrupt(sys, INT_PRIO_CONSOLE_IO);
                break;
            case 3:
                printf("  [EVENT @%lu] Timer tick — raising IRQ\n", sys->master_beats);
                cpu_raise_interrupt(sys, INT_PRIO_TIMER);
                break;
            default: break;
        }
        free(ev);
    }
}

void scheduler_shutdown(system_t *sys) {
    while (sys->event_queue) {
        scheduler_event_t *ev = sys->event_queue;
        sys->event_queue = sys->event_queue->next;
        free(ev);
    }
    printf("[SCHED] Event queue cleared and shut down.\n");
}

void scheduler_schedule_timer(system_t *sys, uint64_t delay_beats) {
    scheduler_schedule(sys, delay_beats, SCHED_EVT_TIMER_IRQ, 0);
}
