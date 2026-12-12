#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/sys/printk.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/drivers/led.h>
#include <zephyr/drivers/led/lp50xx.h>
#include <zephyr/dt-bindings/led/led.h>

#include "leds.h"

const struct device* lp50xx_dev = DEVICE_DT_GET_ANY(ti_lp5009);

/*
 * The following colors are shown in the given order. Each row index is sorted
 * in RGB order.
 */
static uint8_t colors[][3] = {
    {0xFF, 0x00, 0x00}, /* Red    */
    {0x00, 0xFF, 0x00}, /* Green  */
    {0x00, 0x00, 0xFF}, /* Blue   */
    {0xFF, 0xFF, 0xFF}, /* White  */
    {0xFF, 0xFF, 0x00}, /* Yellow */
    {0xFF, 0x00, 0xFF}, /* Purple */
    {0x00, 0xFF, 0xFF}, /* Cyan   */
    {0xF4, 0x79, 0x20}, /* Orange */
};

/*
 * Prepare a color buffer for a single LED using its color mapping and the
 * desired color index.
 */
static int prepare_color_buffer(const struct led_info* info, uint8_t* buf, uint8_t color_idx) {
  uint8_t color;

  for (color = 0; color < info->num_colors; color++) {
    switch (info->color_mapping[color]) {
      case LED_COLOR_ID_RED:
        buf[color] = colors[color_idx][0];
        continue;
      case LED_COLOR_ID_GREEN:
        buf[color] = colors[color_idx][1];
        continue;
      case LED_COLOR_ID_BLUE:
        buf[color] = colors[color_idx][2];
        continue;
      default:
        printk("Invalid color: %d", info->color_mapping[color]);
        return -EINVAL;
    }
  }

  return 0;
}

int leds_set_color(unsigned int led, led_color_t color) {
  const struct led_info* info;
  int err;
  uint8_t buf[3];

  err = led_get_info(lp50xx_dev, led, &info);
  if (err < 0) {
    printk("Failed to get LED %d info", led);
    return err;
  }

  err = prepare_color_buffer(info, buf, color);
  if (err < 0) {
    printk("Failed to set color buffer, err=%d", err);
    return err;
  }
  err = led_set_color(lp50xx_dev, led, 3, buf);
  if (err < 0) {
    printk(
        "Failed to set LED %d color to "
        "%02x:%02x:%02x, err=%d",
        led, buf[0], buf[1], buf[2], err);
    return err;
  }

  /* Turn LED on. */
  err = led_on(lp50xx_dev, led);
  return 0;
}

int leds_init(void) {
  if (lp50xx_dev) {
    printk("Found LED controller %s\n", lp50xx_dev->name);

    if (!device_is_ready(lp50xx_dev)) {
      printk("LED controller %s is not ready", lp50xx_dev->name);
      return -ENODEV;
    }
  }
  return 0;
}