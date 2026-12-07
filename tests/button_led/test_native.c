#include <assert.h>
#include <stdint.h>
#include "indication/indication.h"
#include "bsp/drivers/led/led.h"
#include "bsp/drivers/ws2812b/ws2812b_conf.h"
_Static_assert(LED_BUTTON == 4 && WS2812B_NUM == 5, "D23 must be fifth");
static LedColor colors[LED_NUM];
static uint32_t seen;
void led_init(void) {}
void led_set(LedName n, LedColor c) { assert(n < LED_NUM); colors[n] = c; }
void led_set_rgb(LedName n, uint8_t r, uint8_t g, uint8_t b) {
    assert(n == LED_BUTTON); seen = ((uint32_t)r << 16) | ((uint32_t)g << 8) | b;
}
int main(void) {
    indication_init(); indication_update(20); assert(seen == 0);
    assert(colors[LED_BUTTON] == LED_COLOR_OFF);
    // REQ-LED-023: compare every frame, including both phases of CC/alarm.
    for (int state = INDICATION_STATE_OFF; state <= INDICATION_STATE_ALARM; state++) {
        indication_set_state(LED_OUT, state);
        for (int frame = 0; frame < 250; frame++) {
            indication_update(20);
            assert(colors[LED_BUTTON] == colors[LED_OUT]);
        }
    }
    indication_set_state(LED_OUT, INDICATION_STATE_NORM);
    int values[][3] = {{32,0,0},{0,32,0},{0,0,32},{16,16,16},{0,0,0},{63,63,63}};
    for (unsigned i=0; i<sizeof(values)/sizeof(values[0]); ++i) {
        assert(indication_button_rgb_set(values[i][0], values[i][1], values[i][2]));
        for (int j=0; j<100; ++j) indication_update(20);
        assert(seen == indication_button_rgb_get());
        assert(colors[LED_OUT] == LED_COLOR_MAGENTA);
        assert(colors[LED_USB] == LED_COLOR_OFF && colors[LED_USR] == LED_COLOR_OFF && colors[LED_IN] == LED_COLOR_OFF);
    }
    for (int c=0;c<3;c++) {
        int args[3]={0,0,0}; args[c]=-1;
        assert(!indication_button_rgb_set(args[0],args[1],args[2]));
        args[c]=64; assert(!indication_button_rgb_set(args[0],args[1],args[2]));
        assert(indication_button_rgb_get()==0x3f3f3f);
    }
    // REQ-LED-024: return from diagnostics at the current OUT phase.
    indication_set_state(LED_OUT, INDICATION_STATE_ALARM);
    indication_update(260);
    indication_button_follow_out();
    indication_update(20);
    assert(colors[LED_BUTTON] == colors[LED_OUT]);
    indication_init(); indication_update(20);
    assert(indication_button_rgb_get()==0 && colors[LED_BUTTON]==LED_COLOR_OFF);
    return 0;
}
