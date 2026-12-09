#include <stdint.h>
static float voltage;
void set_adc_voltage(float value) { voltage = value; }
float adc_manager_read(uint32_t channel) { (void)channel; return voltage; }
