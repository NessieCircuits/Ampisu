#include <zephyr/kernel.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/sys/printk.h>
#include <zephyr/logging/log.h>

#include "cal.h"
#include "pon.h"
#include "ldo_control.h"
#include "prereg.h"
#include "measurement.h"
#include "leds.h"
#include "channel_manager.h"
#include "protocol.h"
#include "scpi.h"
#include "usb.h"
#include "sfunc.h"
#include "rp_adc.h"

LOG_MODULE_REGISTER(main, CONFIG_APP_LOG_LEVEL);

BUILD_ASSERT(DT_NODE_HAS_COMPAT(DT_CHOSEN(zephyr_console), zephyr_cdc_acm_uart),
             "Console device is not ACM CDC UART device");

/* Power switches from device tree */
static const struct gpio_dt_spec switch_power = GPIO_DT_SPEC_GET(DT_NODELABEL(switch_power), gpios);
static const struct gpio_dt_spec switch_channel0 = GPIO_DT_SPEC_GET(DT_NODELABEL(switch_channel0), gpios);
static const struct gpio_dt_spec switch_channel1 = GPIO_DT_SPEC_GET(DT_NODELABEL(switch_channel1), gpios);

#if !DT_NODE_EXISTS(DT_NODELABEL(debug_gpio))
#error "Overlay for power output node not properly defined."
#endif

static const struct gpio_dt_spec debug_pin = GPIO_DT_SPEC_GET_OR(DT_NODELABEL(debug_gpio), gpios, {0});

/*
 * USB-C CC sense: the ADC taps the midpoint of each CC line's Rd pulldown,
 * which is split into two resistors in series (2.7k to CC, 2.4k to GND,
 * 5.1k total - matching the USB-C sink Rd spec). The ADC therefore reads
 * only the GND-side resistor's share of the CC voltage, so scale the
 * reading back up before classifying it.
 */
#define CC_DIVIDER_SCALE ((2.4f + 2.7f) / 2.4f) /* (R_top + R_bottom) / R_bottom */

/*
 * USB Type-C Rp detection thresholds, in terms of the actual CC voltage
 * (DFP Rp vs. Rd = 5.1k, see USB Type-C spec table 4-36/4-37):
 *   - below CC_THRESHOLD_1A5_V: default USB current (Rp = 56k) or no CC at
 *     all (e.g. a plain USB-A connection, which has no CC pins)
 *   - CC_THRESHOLD_1A5_V to CC_THRESHOLD_3A_V: 1.5A host (Rp = 22k)
 *   - above CC_THRESHOLD_3A_V: 3.0A host (Rp = 10k)
 */
#define CC_THRESHOLD_1A5_V 0.66f
#define CC_THRESHOLD_3A_V 1.23f

/*
 * Restore saved output states at power-on only if the host advertises at
 * least this much current; below it (default USB / USB-A), the setpoints are
 * restored but outputs stay off, to avoid a brownout/reset loop on a weak
 * source with a heavy load.
 */
#define PON_MIN_CC_V CC_THRESHOLD_1A5_V

static const char* classify_usb_source(float cc_voltage) {
  if (cc_voltage < CC_THRESHOLD_1A5_V) {
    return "USB-A (or default USB-C, 900mA)";
  } else if (cc_voltage < CC_THRESHOLD_3A_V) {
    return "USB-C host, 1.5A limit";
  } else {
    return "USB-C host, 3A limit";
  }
}

int main(void) {
  int ret;

  k_msleep(100);
  ret = usb_init();
  if (ret != 0) {
    LOG_ERR("Failed to enable USB device support");
    return 0;
  }

  /* Configure all power switches as outputs, initially inactive */
  ret = gpio_pin_configure_dt(&switch_power, GPIO_OUTPUT_INACTIVE);
  if (ret < 0) {
    LOG_ERR("Failed to configure power switch");
    return ret;
  }

  ret = gpio_pin_configure_dt(&switch_channel0, GPIO_OUTPUT_INACTIVE);
  if (ret < 0) {
    LOG_ERR("Failed to configure channel 0 switch");
    return ret;
  }

  ret = gpio_pin_configure_dt(&switch_channel1, GPIO_OUTPUT_INACTIVE);
  if (ret < 0) {
    LOG_ERR("Failed to configure channel 1 switch");
    return ret;
  }

  ret = gpio_pin_configure_dt(&debug_pin, GPIO_OUTPUT_INACTIVE);
  if (ret < 0) {
    LOG_ERR("Failed to configure debug pin");
    return ret;
  }

  k_msleep(1000);

  /* Initialize ADC module */
  ret = rp_adc_init();
  if (ret) {
    LOG_ERR("Failed to initialize ADC (err %d)", ret);
    return -1;
  }

  /* Read the USB-C CC tap voltage and classify the host's current advertisement */
  float cc_tap_voltage;
  float cc_voltage = 0.0f; /* stays 0 (default USB) if CC can't be read */
  ret = rp_adc_read_voltage(&cc_tap_voltage);
  if (ret == ADC_SUCCESS) {
    cc_voltage = cc_tap_voltage * CC_DIVIDER_SCALE;
    LOG_INF("CC voltage: %.3f V -> %s", (double)cc_voltage, classify_usb_source(cc_voltage));
  } else if (ret == ADC_ERROR_NO_VALID) {
    /* Neither CC line is pulled up: no CC at all, e.g. USB-A */
    LOG_INF("No CC detected -> %s", classify_usb_source(0.0f));
  } else {
    LOG_WRN("CC read returned error code: %d", ret);
    /* Print raw values for diagnostics */
    uint16_t adc0_mv, adc1_mv;
    if (rp_adc_read_raw(&adc0_mv, &adc1_mv) == ADC_SUCCESS) {
      LOG_INF("Raw ADC values - CH0: %d mV, CH1: %d mV", adc0_mv, adc1_mv);
    }
  }

  /* Enable main power */
  gpio_pin_set_dt(&switch_power, 1);
  LOG_INF("Main power enabled");

  k_msleep(250);

  leds_init();

  /* Enable both flyback channels */
  gpio_pin_set_dt(&switch_channel0, 1);

  k_msleep(250);

  gpio_pin_set_dt(&switch_channel1, 1);

  k_msleep(250);

  LOG_INF("Flyback channels enabled");

  /* Load calibration before any DAC/ADC conversion; falls back to nominal */
  ret = cal_init();
  if (ret) {
    LOG_WRN("Calibration storage unavailable (err %d)", ret);
  }

  /* Initialize measurement module */
  ret = measurement_init();
  if (ret) {
    LOG_ERR("Failed to initialize measurement module (err %d)", ret);
    return -1;
  }

  /* Initialize LDO control module after flyback is enabled */
  ret = ldo_control_init();
  if (ret) {
    LOG_ERR("Failed to initialize LDO control (err %d)", ret);
    return -1;
  }

  /* Initialize preregulator control module */
  ret = prereg_init();
  if (ret) {
    LOG_ERR("Failed to initialize preregulator control (err %d)", ret);
    return -1;
  }

  /* Initialize channel manager: channel state machine + monitoring thread */
  ret = channel_manager_init();
  if (ret) {
    LOG_ERR("Failed to initialize channel manager (err %d)", ret);
    return -1;
  }

  /* Apply the power-on state (setpoints, outputs on, aux) if enabled */
  ret = pon_init();
  if (ret == 0) {
    struct pon_state pon;

    pon_get(&pon);
    if (pon.enabled) {
      bool allow_enable = cc_voltage >= PON_MIN_CC_V;

      if (!allow_enable) {
        LOG_WRN("Power source advertises < 1.5 A: restoring setpoints with outputs off");
      }
      ret = pon_apply(allow_enable);
      if (ret) {
        LOG_ERR("Applying power-on state failed (err %d)", ret);
      }
    }
  }

  /* Initialize the SCPI control interface (own USB CDC-ACM instance) */
  ret = scpi_init();
  if (ret) {
    LOG_ERR("Failed to initialize SCPI interface (err %d)", ret);
    return -1;
  }

  /* Start command interface: WebUSB speaks the same SCPI language as the
   * dedicated SCPI UART (see scpi.h) */
  LOG_INF("Command parser ready");
  printk("\nAmpisu SCPI Command Interface (also available over WebUSB)\n");
  printk("Commands:\n");
  printk("  SOURce<n>:VOLTage <v>   - Set channel <n> voltage setpoint\n");
  printk("  SOURce<n>:CURRent <a>   - Set channel <n> current limit setpoint\n");
  printk("  OUTPut<n> ON|OFF        - Enable/disable channel <n> output\n");
  printk("  MEASure<n>:VOLTage?     - Read channel <n> measured voltage\n");
  printk("  MEASure<n>:CURRent?     - Read channel <n> measured current\n");
  printk("  OUTPut:AUX ON|OFF       - Enable/disable the auxiliary output\n");
  printk("  *IDN? / *RST / *CLS / *OPC?\n");
  printk("Examples:\n");
  printk("  SOUR1:VOLT 3.5          - Set channel 1 voltage to 3.5V\n");
  printk("  SOUR2:CURR 0.02         - Set channel 2 current limit to 0.02A\n");
  printk("  OUTP1 ON                - Enable channel 1\n");
  printk("> ");

  uint8_t data_buf[64];

  while (1) {
    int len = sfunc_recv(data_buf, sizeof(data_buf) - 1, K_FOREVER);
    LOG_INF("Rx %d WebUSB\n", len);

    // Null-terminate the received data
    data_buf[len] = '\0';

    protocol_handle_command((const char*)data_buf);

    k_msleep(10);
  }
}
