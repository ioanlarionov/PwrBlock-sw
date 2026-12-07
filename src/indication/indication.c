/*
 * Copyright 2026 Everypin
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include "indication.h"

#include "bsp/drivers/led/led.h"

#include <stdbool.h>

typedef enum
{
    INDICATION_EFFECT_OFF,
    INDICATION_EFFECT_STATIC,
    INDICATION_EFFECT_BLINK,
} IndicationEffect;

typedef struct
{
    IndicationEffect effect;
    LedColor         color;
    uint32_t         tick_count;
    uint16_t         period;
    bool             is_on;
} IndicationLed;

static IndicationLed leds[LED_NUM];
// One aligned word transfers the request from SCPI to the sole LED-render task.
static volatile uint32_t button_rgb;
#define BUTTON_DIAGNOSTIC_ACTIVE (1UL << 24)

int indication_button_rgb_set(int32_t red, int32_t green, int32_t blue)
{
    if (red < 0 || red > 63 || green < 0 || green > 63 || blue < 0 || blue > 63)
        return 0;
    button_rgb = BUTTON_DIAGNOSTIC_ACTIVE | ((uint32_t)red << 16) |
                 ((uint32_t)green << 8) | (uint32_t)blue;
    return 1;
}

uint32_t indication_button_rgb_get(void)
{
    return button_rgb & 0xFFFFFFU;
}

void indication_button_follow_out(void)
{
    button_rgb = 0;
}

void indication_init(void)
{
    button_rgb = 0;
    led_init();

    for (uint32_t i = 0; i < LED_NUM; i++) {
        indication_set_state(i, INDICATION_STATE_OFF);
    }
}

void indication_set_state(LedName name, IndicationState state)
{
    if ((unsigned)name >= LED_NUM) return;
    leds[name].is_on = false;
    switch (state) {
        case INDICATION_STATE_OFF: {
            leds[name].color      = LED_COLOR_OFF;
            leds[name].effect     = INDICATION_EFFECT_OFF;
            leds[name].period     = 0;
            leds[name].tick_count = 0;
            break;
        }
        case INDICATION_STATE_NORM: {
            leds[name].color      = LED_COLOR_MAGENTA;
            leds[name].effect     = INDICATION_EFFECT_STATIC;
            leds[name].period     = 0;
            leds[name].tick_count = 0;
            break;
        }
        case INDICATION_STATE_ACT: {
            leds[name].color      = LED_COLOR_MAGENTA;
            leds[name].effect     = INDICATION_EFFECT_BLINK;
            leds[name].period     = 1000;
            leds[name].tick_count = 0;
            break;
        }
        case INDICATION_STATE_CONSTRAIN: {
            leds[name].color      = LED_COLOR_YELLOW;
            leds[name].effect     = INDICATION_EFFECT_STATIC;
            leds[name].period     = 0;
            leds[name].tick_count = 0;
            break;
        }
        case INDICATION_STATE_WARNING: {
            leds[name].color      = LED_COLOR_YELLOW;
            leds[name].effect     = INDICATION_EFFECT_BLINK;
            leds[name].period     = 2000;
            leds[name].tick_count = 0;
            break;
        }
        case INDICATION_STATE_ALARM: {
            leds[name].color      = LED_COLOR_RED;
            leds[name].effect     = INDICATION_EFFECT_BLINK;
            leds[name].period     = 500;
            leds[name].tick_count = 0;
            break;
        }
        default: {
            break;
        }
    }
}

void indication_update(uint32_t ticks)
{
    const uint32_t rgb = button_rgb;
    LedColor out_color = LED_COLOR_OFF;
    for (uint32_t i = 0; i < LED_NUM; i++) {
        if (i == LED_BUTTON) {
            continue;
        }
        IndicationLed* led_i = &leds[i];

        switch (led_i->effect) {
            case INDICATION_EFFECT_OFF:
            case INDICATION_EFFECT_STATIC: {
                led_set(i, led_i->color);
                if (i == LED_OUT) out_color = led_i->color;
                break;
            }
            case INDICATION_EFFECT_BLINK: {
                led_i->tick_count += ticks;

                if (led_i->tick_count >= (led_i->period / 2)) {
                    led_i->is_on      = !led_i->is_on;
                    led_i->tick_count = 0;
                }
                led_set(i, led_i->is_on ? led_i->color : LED_COLOR_OFF);
                if (i == LED_OUT) {
                    out_color = led_i->is_on ? led_i->color : LED_COLOR_OFF;
                }
                break;
            }
        }
    }
    // Copy the rendered OUT frame, including its blink phase and brightness.
    if (rgb & BUTTON_DIAGNOSTIC_ACTIVE) {
        led_set_rgb(LED_BUTTON, (rgb >> 16) & 0xFF, (rgb >> 8) & 0xFF, rgb & 0xFF);
    }
    else {
        led_set(LED_BUTTON, out_color);
    }
}
