#include "include/vme.h"
#include <stdio.h>

void bus_sync_step(system_t *sys) {
    sys->master_beats++;
    gpc_net_poll(sys);
    scheduler_process(sys);
    if (sys->bus.smac_dma_active) {
        if (sys->bus.smac_bytes_left > 0) {
            uint32_t chunk = sys->bus.smac_bytes_left > 64 ? 64 : sys->bus.smac_bytes_left;
            sys->bus.smac_bytes_left -= chunk;
        } else {
            sys->bus.smac_dma_active = false;
            cpu_raise_interrupt(sys, INT_PRIO_DISC_DMA);
            printf("[BUS_SYNC @ Beat %lu] SMAC DMA Transfer Complete (IRQ Raised).\n", sys->master_beats);
        }
    }
}

void bus_sync_run(system_t *sys, uint64_t max_cycles) {
    uint64_t start = sys->master_beats;
    while (sys->master_beats < start + max_cycles) {
        bus_sync_step(sys);
    }
    double elapsed_ms = ((sys->master_beats - start) * BEAT_NS) / 1000000.0;
    printf("[PROFILER] Executed %lu beats in %.2f ms\n", sys->master_beats - start, elapsed_ms);
}
