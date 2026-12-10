#include "button_action.h"
#include "bsp/drivers/lm51772/lm51772.h"
#include "monitor/monitor_task.h"
#include "regulator/regulator_task.h"

void button_short_press(void)
{
    /* Capture before inspecting the monitor: a later trip/clear must not turn
     * this old press into a new output-enable command. */
    uint32_t generation = lm51772_output_generation();
    if (monitor_protection_faults()) {
        (void)monitor_protection_clear();
        return;
    }
    regulator_output_set_generation(!regulator_output_get(), generation);
}
