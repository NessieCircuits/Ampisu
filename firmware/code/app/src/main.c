#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/sys/printk.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/usb/usbd.h>
#include <zephyr/drivers/led.h>
#include <zephyr/drivers/led/lp50xx.h>
#include <zephyr/dt-bindings/led/led.h>
#include <zephyr/console/console.h>
#include <zephyr/drivers/adc.h>
#include <math.h>
#include <string.h>

#include "ldo_control.h"
#include "sample_usbd.h"
#include "command_parser.h"
#include "rp_adc.h"
#include "usb.h"
#include "sfunc.h"
#include "measurement.h"
#include "leds.h"
#include "prereg.h"

LOG_MODULE_REGISTER(main, CONFIG_APP_LOG_LEVEL);

/* Define NAN if not available */
#ifndef NAN
#define NAN (0.0f / 0.0f)
#endif

BUILD_ASSERT(DT_NODE_HAS_COMPAT(DT_CHOSEN(zephyr_console), zephyr_cdc_acm_uart),
             "Console device is not ACM CDC UART device");

/* Measurement data structure for both channels */
struct channel_measurements {
  float voltage;
  float current;
  uint64_t timestamp_ms;
  bool in_current_limit; /* True if channel is in current limit mode */
};

static struct channel_measurements measurements[CHANNEL_MAX];
static K_MUTEX_DEFINE(measurements_mutex);

/* Channel state and settings */
struct channel_state {
  bool enabled;                         /* Channel enable state */
  float voltage_setpoint;               /* Desired voltage (V) */
  float current_setpoint;               /* Desired current limit (A) */
  uint64_t current_limit_entry_time_ms; /* Timestamp when current limit entered */
  bool prereg_reduced;                  /* True if prereg was adjusted for current limit */
};

static struct channel_state channel_states[CHANNEL_MAX] = {
    {.enabled = false, .voltage_setpoint = 0.0f, .current_setpoint = 0.0f},
    {.enabled = false, .voltage_setpoint = 0.0f, .current_setpoint = 0.0f},
};
static K_MUTEX_DEFINE(channel_state_mutex);

/* Aux channel state */
static bool aux_enabled = false;
static K_MUTEX_DEFINE(aux_state_mutex);

/* Current limit detection thresholds */
#define CURRENT_LIMIT_THRESHOLD_A 0.010f /* 10mA */
#define VOLTAGE_DROP_THRESHOLD_V 0.050f  /* 50mV */

/* Preregulator dynamic adjustment settings */
#define CURRENT_LIMIT_DEBOUNCE_MS 100 /* Wait time before adjusting prereg */
#define PREREG_HEADROOM_V 2.0f        /* Voltage above output */
#define PREREG_MIN_V 3.8f             /* Minimum preregulator voltage */

/* Status response structure (packed for binary transmission) */
struct __attribute__((packed)) device_status {
  float ch0_voltage;         /* Channel 0 measured voltage (V) */
  float ch0_current;         /* Channel 0 measured current (A) */
  uint8_t ch0_enabled;       /* Channel 0 enabled (1) or disabled (0) */
  uint8_t ch0_current_limit; /* Channel 0 in current limit (1) or CV mode (0) */

  float ch1_voltage;         /* Channel 1 measured voltage (V) */
  float ch1_current;         /* Channel 1 measured current (A) */
  uint8_t ch1_enabled;       /* Channel 1 enabled (1) or disabled (0) */
  uint8_t ch1_current_limit; /* Channel 1 in current limit (1) or CV mode (0) */

  uint8_t aux_enabled; /* Aux channel enabled (1) or disabled (0) */
  uint8_t reserved;    /* Reserved for alignment */
};

#define I2C_DAC_FB_ADDR (0x48)

const struct device* i2c_a_dev = DEVICE_DT_GET(DT_NODELABEL(i2c0));

/* Power switches from device tree */
static const struct gpio_dt_spec switch_power = GPIO_DT_SPEC_GET(DT_NODELABEL(switch_power), gpios);
static const struct gpio_dt_spec switch_channel0 = GPIO_DT_SPEC_GET(DT_NODELABEL(switch_channel0), gpios);
static const struct gpio_dt_spec switch_channel1 = GPIO_DT_SPEC_GET(DT_NODELABEL(switch_channel1), gpios);
static const struct gpio_dt_spec switch_aux = GPIO_DT_SPEC_GET(DT_NODELABEL(switch_aux), gpios);

#if !DT_NODE_EXISTS(DT_NODELABEL(debug_gpio))
#error "Overlay for power output node not properly defined."
#endif

static const struct gpio_dt_spec debug_pin = GPIO_DT_SPEC_GET_OR(DT_NODELABEL(debug_gpio), gpios, {0});

int leds_init(void);
static void update_channel_led(channel_t channel);

/**
 * @brief Calculate preregulator voltage based on operating mode
 *
 * @param voltage_setpoint User-configured voltage setpoint
 * @param in_current_limit True if channel is in current limit mode
 * @param measured_voltage Measured output voltage (only used in current limit mode)
 * @return Calculated preregulator voltage
 */
static float calculate_prereg_voltage(float voltage_setpoint, bool in_current_limit, float measured_voltage) {
  float prereg;

  if (in_current_limit) {
    /* In current limit: reduce to measured + headroom to minimize LDO losses */
    prereg = measured_voltage + PREREG_HEADROOM_V;
  } else {
    /* Normal CV mode: setpoint + headroom */
    prereg = voltage_setpoint + PREREG_HEADROOM_V;
  }

  /* Apply minimum preregulator voltage */
  if (prereg < PREREG_MIN_V) {
    prereg = PREREG_MIN_V;
  }

  return prereg;
}

int aux_switch_set(bool enable) {
  int ret = gpio_pin_set_dt(&switch_aux, enable ? 1 : 0);

  /* Update state and LED 2 for aux channel */
  if (ret == 0) {
    k_mutex_lock(&aux_state_mutex, K_FOREVER);
    aux_enabled = enable;
    k_mutex_unlock(&aux_state_mutex);

    /* Aux disabled: Blue, Aux enabled: Green */
    leds_set_color(2, enable ? LED_COLOR_GREEN : LED_COLOR_BLUE);
  }

  return ret;
}

/* Monitoring thread - reads voltage and current periodically */
#define MONITOR_STACK_SIZE 2048
#define MONITOR_PRIORITY 5
#define MONITOR_PERIOD_MS 10 /* Read every 100ms */

static void monitoring_thread(void* arg1, void* arg2, void* arg3) {
  ARG_UNUSED(arg1);
  ARG_UNUSED(arg2);
  ARG_UNUSED(arg3);

  LOG_INF("Monitoring thread started");

  while (1) {
    /* Read measurements for both channels */
    for (int ch = 0; ch < CHANNEL_MAX; ch++) {
      float voltage = 0.0f, current = 0.0f;
      int ret_v = MEAS_SUCCESS, ret_i = MEAS_SUCCESS;
      bool enabled;

      /* Check if channel is enabled */
      k_mutex_lock(&channel_state_mutex, K_FOREVER);
      enabled = channel_states[ch].enabled;
      k_mutex_unlock(&channel_state_mutex);

      /* Only read measurements if channel is enabled */
      if (enabled) {
        ret_v = measurement_read_voltage(ch, &voltage);
        ret_i = measurement_read_current(ch, &current);
      }
      /* If disabled, voltage and current remain 0.0 */

      /* Update measurements with mutex protection */
      k_mutex_lock(&measurements_mutex, K_FOREVER);
      if (enabled) {
        if (ret_v == MEAS_SUCCESS) {
          measurements[ch].voltage = voltage;
        }
        if (ret_i == MEAS_SUCCESS) {
          measurements[ch].current = current;
        }
      } else {
        /* Channel disabled: report 0V, 0A */
        measurements[ch].voltage = 0.0f;
        measurements[ch].current = 0.0f;
      }
      measurements[ch].timestamp_ms = k_uptime_get();
      k_mutex_unlock(&measurements_mutex);

      /* Check for current limit condition (only if enabled) */
      if (enabled && ret_v == MEAS_SUCCESS && ret_i == MEAS_SUCCESS) {
        bool was_in_limit;
        bool is_in_limit = false;

        /* Get previous state and channel settings */
        k_mutex_lock(&measurements_mutex, K_FOREVER);
        was_in_limit = measurements[ch].in_current_limit;
        k_mutex_unlock(&measurements_mutex);

        k_mutex_lock(&channel_state_mutex, K_FOREVER);

        /* Current limit detected when:
         * 1. Measured current is close to setpoint (within 10mA)
         * 2. Measured voltage is below setpoint (by more than 50mV)
         */
        if (channel_states[ch].current_setpoint > 0.0f) {
          float current_diff = fabsf(current - channel_states[ch].current_setpoint);
          float voltage_drop = channel_states[ch].voltage_setpoint - voltage;

          is_in_limit = (current_diff <= CURRENT_LIMIT_THRESHOLD_A) && (voltage_drop >= VOLTAGE_DROP_THRESHOLD_V);
        }

        k_mutex_unlock(&channel_state_mutex);

        /* Update measurement state */
        k_mutex_lock(&measurements_mutex, K_FOREVER);
        measurements[ch].in_current_limit = is_in_limit;
        k_mutex_unlock(&measurements_mutex);

        /* Handle preregulator adjustment for sustained current limit */
        if (is_in_limit && !was_in_limit) {
          /* Just entered current limit - start debounce timer */
          k_mutex_lock(&channel_state_mutex, K_FOREVER);
          channel_states[ch].current_limit_entry_time_ms = k_uptime_get();
          k_mutex_unlock(&channel_state_mutex);

          LOG_WRN("CH%d: Entered current limit mode (I=%.3fA, V=%.3fV)", ch, current, voltage);

        } else if (is_in_limit && was_in_limit) {
          /* Still in current limit - check if debounce expired */
          k_mutex_lock(&channel_state_mutex, K_FOREVER);
          uint64_t time_in_cl = k_uptime_get() - channel_states[ch].current_limit_entry_time_ms;

          if (!channel_states[ch].prereg_reduced && time_in_cl >= CURRENT_LIMIT_DEBOUNCE_MS) {
            /* Debounce expired - reduce preregulator */
            float prereg = calculate_prereg_voltage(channel_states[ch].voltage_setpoint, true, voltage);
            k_mutex_unlock(&channel_state_mutex);

            int ret = prereg_set_voltage(ch, prereg);
            if (ret == 0) {
              k_mutex_lock(&channel_state_mutex, K_FOREVER);
              channel_states[ch].prereg_reduced = true;
              k_mutex_unlock(&channel_state_mutex);
              LOG_INF("CH%d: Reduced prereg to %.3fV (Vout=%.3fV)", ch, (double)prereg, (double)voltage);
            }
          } else {
            k_mutex_unlock(&channel_state_mutex);
          }

        } else if (!is_in_limit && was_in_limit) {
          /* Exited current limit - restore normal prereg */
          k_mutex_lock(&channel_state_mutex, K_FOREVER);
          if (channel_states[ch].prereg_reduced) {
            float prereg = calculate_prereg_voltage(channel_states[ch].voltage_setpoint, false, 0);
            channel_states[ch].prereg_reduced = false;
            k_mutex_unlock(&channel_state_mutex);

            int ret = prereg_set_voltage(ch, prereg);
            if (ret == 0) {
              LOG_INF("CH%d: Restored prereg to %.3fV", ch, (double)prereg);
            }
          } else {
            k_mutex_unlock(&channel_state_mutex);
          }

          LOG_INF("CH%d: Exited current limit mode", ch);
        }
      } else if (!enabled) {
        /* Channel disabled: clear current limit flag */
        k_mutex_lock(&measurements_mutex, K_FOREVER);
        measurements[ch].in_current_limit = false;
        k_mutex_unlock(&measurements_mutex);
      }

      /* Log errors if any */
      if (ret_v != MEAS_SUCCESS) {
        LOG_WRN("Failed to read voltage on CH%d: %d", ch, ret_v);
      }
      if (ret_i != MEAS_SUCCESS) {
        LOG_WRN("Failed to read current on CH%d: %d", ch, ret_i);
      }

      /* Update LED status for this channel */
      update_channel_led(ch);
    }

    /* Log measurements for both channels with current limit indicator */
    k_mutex_lock(&measurements_mutex, K_FOREVER);
    LOG_DBG("CH0: %.3fV %.3fA CL=%d | CH1: %.3fV %.3fA CL=%d", measurements[CHANNEL_A].voltage,
            measurements[CHANNEL_A].current, measurements[CHANNEL_A].in_current_limit ? 1 : 0,
            measurements[CHANNEL_B].voltage, measurements[CHANNEL_B].current,
            measurements[CHANNEL_B].in_current_limit ? 1 : 0);
    k_mutex_unlock(&measurements_mutex);

    k_msleep(MONITOR_PERIOD_MS);
  }
}

/* Helper function to get latest measurements for a channel */
int get_channel_measurements(channel_t channel, float* voltage, float* current, uint64_t* timestamp) {
  if (channel >= CHANNEL_MAX) {
    return -1;
  }

  k_mutex_lock(&measurements_mutex, K_FOREVER);
  if (voltage) {
    *voltage = measurements[channel].voltage;
  }
  if (current) {
    *current = measurements[channel].current;
  }
  if (timestamp) {
    *timestamp = measurements[channel].timestamp_ms;
  }
  k_mutex_unlock(&measurements_mutex);

  return 0;
}

/* Helper function to update LED status based on channel state */
static void update_channel_led(channel_t channel) {
  if (channel >= CHANNEL_MAX) {
    return;
  }

  led_color_t color;

  k_mutex_lock(&channel_state_mutex, K_FOREVER);
  bool enabled = channel_states[channel].enabled;
  k_mutex_unlock(&channel_state_mutex);

  k_mutex_lock(&measurements_mutex, K_FOREVER);
  bool in_current_limit = measurements[channel].in_current_limit;
  k_mutex_unlock(&measurements_mutex);

  if (!enabled) {
    /* Disabled: Blue */
    color = LED_COLOR_BLUE;
  } else if (in_current_limit) {
    /* Current limit (CC mode): Red */
    color = LED_COLOR_RED;
  } else {
    /* Constant voltage (CV mode): Green */
    color = LED_COLOR_GREEN;
  }

  leds_set_color(channel, color);
}

/* Helper function to set channel voltage setpoint */
int set_channel_voltage(channel_t channel, float voltage) {
  int ret;
  if (channel >= CHANNEL_MAX) {
    return -1;
  }

  k_mutex_lock(&channel_state_mutex, K_FOREVER);
  channel_states[channel].voltage_setpoint = voltage;

  /* Calculate prereg based on current state */
  bool in_cl = channel_states[channel].prereg_reduced;
  k_mutex_unlock(&channel_state_mutex);

  float measured_v = 0.0f;
  if (in_cl) {
    /* Get current measured voltage for current limit mode */
    k_mutex_lock(&measurements_mutex, K_FOREVER);
    measured_v = measurements[channel].voltage;
    k_mutex_unlock(&measurements_mutex);
  }

  float prereg_voltage = calculate_prereg_voltage(voltage, in_cl, measured_v);

  ret = prereg_set_voltage(channel, prereg_voltage);
  if (ret != 0) {
    LOG_ERR("Failed to set CH%d preregulation voltage", channel);
    return ret;
  }

  /* Only apply to DAC if channel is enabled */
  k_mutex_lock(&channel_state_mutex, K_FOREVER);
  if (channel_states[channel].enabled) {
    ret = ldo_set_voltage(channel, voltage);
  }
  k_mutex_unlock(&channel_state_mutex);

  return ret;
}

/* Helper function to set channel current limit setpoint */
int set_channel_current(channel_t channel, float current) {
  if (channel >= CHANNEL_MAX) {
    return -1;
  }

  k_mutex_lock(&channel_state_mutex, K_FOREVER);
  channel_states[channel].current_setpoint = current;

  /* Only apply to DAC if channel is enabled */
  int ret = 0;
  if (channel_states[channel].enabled) {
    ret = ldo_set_ilim(channel, current);
  }
  k_mutex_unlock(&channel_state_mutex);

  return ret;
}

/* Helper function to enable a channel */
int enable_channel(channel_t channel) {
  if (channel >= CHANNEL_MAX) {
    return -1;
  }

  k_mutex_lock(&channel_state_mutex, K_FOREVER);

  if (!channel_states[channel].enabled) {
    /* Apply stored setpoints to DAC */
    int ret_v = ldo_set_voltage(channel, channel_states[channel].voltage_setpoint);
    int ret_i = ldo_set_ilim(channel, channel_states[channel].current_setpoint);

    if (ret_v == 0 && ret_i == 0) {
      channel_states[channel].enabled = true;
      k_mutex_unlock(&channel_state_mutex);

      /* Update LED to green (CV mode initially) */
      leds_set_color(channel, LED_COLOR_GREEN);

      return 0;
    } else {
      k_mutex_unlock(&channel_state_mutex);
      return -1;
    }
  }

  k_mutex_unlock(&channel_state_mutex);
  return 0; /* Already enabled */
}

/* Helper function to disable a channel */
int disable_channel(channel_t channel) {
  if (channel >= CHANNEL_MAX) {
    return -1;
  }

  k_mutex_lock(&channel_state_mutex, K_FOREVER);

  if (channel_states[channel].enabled) {
    /* Write 0s to DAC */
    int ret_v = ldo_set_voltage(channel, 0.0f);
    int ret_i = ldo_set_ilim(channel, 0.0f);

    if (ret_v == 0 && ret_i == 0) {
      channel_states[channel].enabled = false;
      /* Reset preregulator state */
      channel_states[channel].prereg_reduced = false;
      channel_states[channel].current_limit_entry_time_ms = 0;
      k_mutex_unlock(&channel_state_mutex);

      /* Update LED to blue (disabled) */
      leds_set_color(channel, LED_COLOR_BLUE);

      return 0;
    } else {
      k_mutex_unlock(&channel_state_mutex);
      return -1;
    }
  }

  k_mutex_unlock(&channel_state_mutex);
  return 0; /* Already disabled */
}

int main(void) {
  uint8_t read_data[2];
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

  ret = gpio_pin_configure_dt(&switch_aux, GPIO_OUTPUT_INACTIVE);
  if (ret < 0) {
    LOG_ERR("Failed to configure aux switch");
    return ret;
  }

  ret = gpio_pin_configure_dt(&debug_pin, GPIO_OUTPUT_INACTIVE);
  if (ret < 0) {
    LOG_ERR("Failed to configure debug pin");
    return ret;
  }

  /* Enable main power */
  gpio_pin_set_dt(&switch_power, 1);
  LOG_INF("Main power enabled");

  leds_init();

  /* Initialize all LEDs to blue (disabled state) */
  leds_set_color(0, LED_COLOR_BLUE); /* Channel 0 */
  leds_set_color(1, LED_COLOR_BLUE); /* Channel 1 */
  leds_set_color(2, LED_COLOR_BLUE); /* Aux channel */

  /* Enable both flyback channels */
  gpio_pin_set_dt(&switch_channel0, 1);
  gpio_pin_set_dt(&switch_channel1, 1);

  LOG_INF("Flyback channels enabled");
  k_msleep(1000);

#if 0
  /* Initialize ADC module */
  ret = rp_adc_init();
  if (ret) {
    LOG_ERR("Failed to initialize ADC (err %d)", ret);
    return -1;
  }
  /* Test on-chip ADC reading */
  float voltage;
  ret = rp_adc_read_voltage(&voltage);
  if (ret == ADC_SUCCESS) {
    LOG_INF("ADC reading: %.3f V", voltage);
  } else {
    LOG_WRN("ADC read returned error code: %d", ret);
    /* Print raw values for diagnostics */
    uint16_t adc0_mv, adc1_mv;
    if (rp_adc_read_raw(&adc0_mv, &adc1_mv) == ADC_SUCCESS) {
      LOG_INF("Raw ADC values - CH0: %d mV, CH1: %d mV", adc0_mv, adc1_mv);
    }
  }
#endif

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

  /* Start monitoring thread */
  static K_THREAD_STACK_DEFINE(monitor_stack, MONITOR_STACK_SIZE);
  static struct k_thread monitor_thread_data;
  k_thread_create(&monitor_thread_data, monitor_stack, K_THREAD_STACK_SIZEOF(monitor_stack), monitoring_thread, NULL,
                  NULL, NULL, MONITOR_PRIORITY, 0, K_NO_WAIT);
  k_thread_name_set(&monitor_thread_data, "monitor");
  LOG_INF("Monitoring thread created");

  /* Initialize both channels to safe defaults */
  ldo_set_voltage(LDO_CHANNEL_A, 0.0);
  ldo_set_ilim(LDO_CHANNEL_A, 0.0);
  ldo_set_voltage(LDO_CHANNEL_B, 0.0);
  ldo_set_ilim(LDO_CHANNEL_B, 0.0);

  /* Start command interface */
  LOG_INF("Command parser ready");
  printk("\nPortSupply Command Interface\n");
  printk("Commands:\n");
  printk("  CH<n>:V=<value>  - Set channel voltage setpoint\n");
  printk("  CH<n>:I=<value>  - Set channel current limit setpoint\n");
  printk("  CH<n>:EN=ON      - Enable channel output\n");
  printk("  CH<n>:EN=OFF     - Disable channel output\n");
  printk("  CH<n>:V?         - Read channel voltage\n");
  printk("  CH<n>:I?         - Read channel current\n");
  printk("Examples:\n");
  printk("  CH0:V=3.5        - Set channel 0 voltage to 3.5V\n");
  printk("  CH1:I=0.02       - Set channel 1 current to 0.02A\n");
  printk("  CH0:EN=ON        - Enable channel 0\n");
  printk("> ");

  uint8_t data_buf[64];
  uint8_t response_buf[64];  // Response buffer (max is device_status struct ~24 bytes)
  size_t response_len;

  while (1) {
    int len = sfunc_recv(data_buf, 64, K_FOREVER);
    LOG_INF("Rx %d WebUSB\n", len);

    // Null-terminate the received data
    data_buf[len] = '\0';

    // Parse command
    command_t cmd;
    ret = command_parser_parse((const char*)data_buf, &cmd);

    if (ret != CMD_SUCCESS) {
      // Parse error - send error response
      response_buf[0] = 0xFF;
      response_len = 1;
    } else {
      // Execute command based on ID
      switch (cmd.id) {
        case CMD_ID_SET_VOLTAGE:
          ret = set_channel_voltage(cmd.channel, cmd.value1);
          if (ret == 0) {
            response_buf[0] = 0x00;  // OK
            LOG_INF("CH%d voltage setpoint: %.3fV", cmd.channel, cmd.value1);
          } else {
            response_buf[0] = 0xFF;  // ERR
            LOG_ERR("Failed to set CH%d voltage", cmd.channel);
          }
          response_len = 1;
          break;

        case CMD_ID_SET_CURRENT:
          ret = set_channel_current(cmd.channel, cmd.value1);
          if (ret == 0) {
            response_buf[0] = 0x00;  // OK
            LOG_INF("CH%d current setpoint: %.3fA", cmd.channel, cmd.value1);
          } else {
            response_buf[0] = 0xFF;  // ERR
            LOG_ERR("Failed to set CH%d current limit", cmd.channel);
          }
          response_len = 1;
          break;

        case CMD_ID_ENABLE_CHANNEL:
          ret = enable_channel(cmd.channel);
          if (ret == 0) {
            response_buf[0] = 0x00;  // OK
            LOG_INF("CH%d enabled (V=%.3fV, I=%.3fA)", cmd.channel, channel_states[cmd.channel].voltage_setpoint,
                    channel_states[cmd.channel].current_setpoint);
          } else {
            response_buf[0] = 0xFF;  // ERR
            LOG_ERR("Failed to enable CH%d", cmd.channel);
          }
          response_len = 1;
          break;

        case CMD_ID_DISABLE_CHANNEL:
          ret = disable_channel(cmd.channel);
          if (ret == 0) {
            response_buf[0] = 0x00;  // OK
            LOG_INF("CH%d disabled", cmd.channel);
          } else {
            response_buf[0] = 0xFF;  // ERR
            LOG_ERR("Failed to disable CH%d", cmd.channel);
          }
          response_len = 1;
          break;

        case CMD_ID_GET_VOLTAGE: {
          float voltage;
          ret = measurement_read_voltage(cmd.channel, &voltage);
          if (ret == MEAS_SUCCESS) {
            memcpy(response_buf, &voltage, sizeof(float));
            LOG_INF("CH%d voltage read: %.3fV", cmd.channel, voltage);
          } else {
            float nan_val = NAN;
            memcpy(response_buf, &nan_val, sizeof(float));
            LOG_ERR("Failed to read CH%d voltage", cmd.channel);
          }
          response_len = sizeof(float);
          break;
        }

        case CMD_ID_GET_CURRENT: {
          float current;
          ret = measurement_read_current(cmd.channel, &current);
          if (ret == MEAS_SUCCESS) {
            memcpy(response_buf, &current, sizeof(float));
            LOG_INF("CH%d current read: %.3fA", cmd.channel, current);
          } else {
            float nan_val = NAN;
            memcpy(response_buf, &nan_val, sizeof(float));
            LOG_ERR("Failed to read CH%d current", cmd.channel);
          }
          response_len = sizeof(float);
          break;
        }

        case CMD_ID_AUX_ENABLE:
          ret = aux_switch_set((bool)(cmd.value1 != 0.0f));
          if (ret == 0) {
            response_buf[0] = 0x00;  // OK
            LOG_INF("AUX switch set to %s", (cmd.value1 != 0.0f) ? "ON" : "OFF");
          } else {
            response_buf[0] = 0xFF;  // ERR
            LOG_ERR("Failed to set AUX switch");
          }
          response_len = 1;
          break;

        case CMD_ID_GET_STATUS: {
          struct device_status status = {0};

          /* Read measurements */
          k_mutex_lock(&measurements_mutex, K_FOREVER);
          status.ch0_voltage = measurements[CHANNEL_A].voltage;
          status.ch0_current = measurements[CHANNEL_A].current;
          status.ch0_current_limit = measurements[CHANNEL_A].in_current_limit ? 1 : 0;

          status.ch1_voltage = measurements[CHANNEL_B].voltage;
          status.ch1_current = measurements[CHANNEL_B].current;
          status.ch1_current_limit = measurements[CHANNEL_B].in_current_limit ? 1 : 0;
          k_mutex_unlock(&measurements_mutex);

          /* Read channel states */
          k_mutex_lock(&channel_state_mutex, K_FOREVER);
          status.ch0_enabled = channel_states[CHANNEL_A].enabled ? 1 : 0;
          status.ch1_enabled = channel_states[CHANNEL_B].enabled ? 1 : 0;
          k_mutex_unlock(&channel_state_mutex);

          /* Read aux state */
          k_mutex_lock(&aux_state_mutex, K_FOREVER);
          status.aux_enabled = aux_enabled ? 1 : 0;
          k_mutex_unlock(&aux_state_mutex);

          /* Copy status structure to response buffer */
          memcpy(response_buf, &status, sizeof(status));
          response_len = sizeof(status);

          LOG_INF("STATUS: CH0=%dV/%.3fA/%s/%s CH1=%.3fV/%.3fA/%s/%s AUX=%s", (int)status.ch0_voltage,
                  status.ch0_current, status.ch0_enabled ? "EN" : "DIS", status.ch0_current_limit ? "CC" : "CV",
                  status.ch1_voltage, status.ch1_current, status.ch1_enabled ? "EN" : "DIS",
                  status.ch1_current_limit ? "CC" : "CV", status.aux_enabled ? "ON" : "OFF");
          break;
        }

        default:
          // Unknown command ID
          response_buf[0] = 0xFF;  // ERR
          response_len = 1;
          LOG_ERR("Unknown command ID: %d", cmd.id);
          break;
      }
    }

    // Send binary response back
    sfunc_send(response_buf, response_len, K_NO_WAIT);
    k_msleep(10);
  }
}
