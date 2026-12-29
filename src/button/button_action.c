#include "button_action.h"
#include "bsp/drivers/lm51772/lm51772.h"
#include "monitor/monitor_task.h"
#include "regulator/regulator_task.h"
#ifdef Q10_COMMISSIONING
#include "regulator/regulator.h"
#endif

void button_short_press(void)
{
#ifdef BENCH_80R
    // A local press is always an immediate stop during the attended run.
    regulator_output_set(false);
    return;
#endif
    /* Capture before inspecting the monitor: a later trip/clear must not turn
     * this old press into a new output-enable command. */
    uint32_t generation = lm51772_output_generation();
    if (monitor_protection_faults()) {
        (void)monitor_protection_clear();
        return;
    }
#ifdef Q10_COMMISSIONING
    StartPhase phase = regulator_start_trace().phase;
    if (phase == START_DISCHARGE || phase == START_RAMP) {
        regulator_output_set_generation(false, generation);
        return;
    }
#endif
    regulator_output_set_generation(!regulator_output_get(), generation);
}
