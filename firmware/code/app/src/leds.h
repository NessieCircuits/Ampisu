#ifndef __LEDS_H_
#define __LEDS_H_

typedef enum {
  LED_COLOR_RED,
  LED_COLOR_GREEN,
  LED_COLOR_BLUE,
  LED_COLOR_WHITE,
  LED_COLOR_YELLOW,
  LED_COLOR_PURPLE,
  LED_COLOR_CYAN,
  LED_COLOR_ORANGE,
} led_color_t;

int leds_init(void);
int leds_set_color(unsigned int led, led_color_t color);

#endif