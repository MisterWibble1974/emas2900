#include "include/vme.h"
#include <stdio.h>

void perf_report(system_t *sys) {
    sys->perf.simulated_runtime_ms = (sys->master_beats * BEAT_NS) / 1000000.0;
    double mips = sys->perf.simulated_runtime_ms > 0 ?
                  (sys->perf.total_instructions / (sys->perf.simulated_runtime_ms / 1000.0)) / 1000000.0 : 0.0;
    printf("\nPERFORMANCE REPORT\n Beats: %lu Time: %.3f ms\n Instr: %lu Throughput: %.2f MIPS\n",
           sys->master_beats, sys->perf.simulated_runtime_ms, sys->perf.total_instructions, mips);
}
