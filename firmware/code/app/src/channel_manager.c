#include "channel_manager.h"

#include <zephyr/kernel.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/logging/log.h>
#include <math.h>

#include "ldo_control.h"
#include "prereg.h"
#include "measurement.h"
#include "leds.h"

LOG_MODULE_REGISTER(channel_manager, CONFIG_APP_LOG_LEVEL);

/* Aux channel power switch, from device tree */
static const struct gpio_dt_spec switch_aux = GPIO_DT_SPEC_GET(DT_NODELABEL(switch_aux), gpios);

/* Measurement data for both channels */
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

/* Monitoring thread */
#define MONITOR_STACK_SIZE 2048
#define MONITOR_PRIORITY 5
#define MONITOR_PERIOD_MS 10 /* Read every 100ms */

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

          LOG_WRN("CH%d: Entered current limit mode (I=%.3fA, V=%.3fV)", channel_to_number(ch), current, voltage);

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
              LOG_INF("CH%d: Reduced prereg to %.3fV (Vout=%.3fV)", channel_to_number(ch), (double)prereg, (double)voltage);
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
              LOG_INF("CH%d: Restored prereg to %.3fV", channel_to_number(ch), (double)prereg);
            }
          } else {
            k_mutex_unlock(&channel_state_mutex);
          }

          LOG_INF("CH%d: Exited current limit mode", channel_to_number(ch));
        }
      } else if (!enabled) {
        /* Channel disabled: clear current limit flag */
        k_mutex_lock(&measurements_mutex, K_FOREVER);
        measurements[ch].in_current_limit = false;
        k_mutex_unlock(&measurements_mutex);
      }

      /* Log errors if any */
      if (ret_v != MEAS_SUCCESS) {
        LOG_WRN("Failed to read voltage on CH%d: %d", channel_to_number(ch), ret_v);
      }
      if (ret_i != MEAS_SUCCESS) {
        LOG_WRN("Failed to read current on CH%d: %d", channel_to_number(ch), ret_i);
      }

      /* Update LED status for this channel */
      update_channel_led(ch);
    }

    /* Log measurements for both channels with current limit indicator */
    k_mutex_lock(&measurements_mutex, K_FOREVER);
    LOG_DBG("CH1: %.3fV %.3fA CL=%d | CH2: %.3fV %.3fA CL=%d", measurements[CHANNEL_A].voltage,
            measurements[CHANNEL_A].current, measurements[CHANNEL_A].in_current_limit ? 1 : 0,
            measurements[CHANNEL_B].voltage, measurements[CHANNEL_B].current,
            measurements[CHANNEL_B].in_current_limit ? 1 : 0);
    k_mutex_unlock(&measurements_mutex);

    k_msleep(MONITOR_PERIOD_MS);
  }
}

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

float get_channel_voltage_setpoint(channel_t channel) {
  if (channel >= CHANNEL_MAX) {
    return 0.0f;
  }

  k_mutex_lock(&channel_state_mutex, K_FOREVER);
  float voltage = channel_states[channel].voltage_setpoint;
  k_mutex_unlock(&channel_state_mutex);

  return voltage;
}

float get_channel_current_setpoint(channel_t channel) {
  if (channel >= CHANNEL_MAX) {
    return 0.0f;
  }

  k_mutex_lock(&channel_state_mutex, K_FOREVER);
  float current = channel_states[channel].current_setpoint;
  k_mutex_unlock(&channel_state_mutex);

  return current;
}

bool channel_is_enabled(channel_t channel) {
  if (channel >= CHANNEL_MAX) {
    return false;
  }

  k_mutex_lock(&channel_state_mutex, K_FOREVER);
  bool enabled = channel_states[channel].enabled;
  k_mutex_unlock(&channel_state_mutex);

  return enabled;
}

bool channel_in_current_limit(channel_t channel) {
  if (channel >= CHANNEL_MAX) {
    return false;
  }

  k_mutex_lock(&measurements_mutex, K_FOREVER);
  bool in_current_limit = measurements[channel].in_current_limit;
  k_mutex_unlock(&measurements_mutex);

  return in_current_limit;
}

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
    LOG_ERR("Failed to set CH%d preregulation voltage", channel_to_number(channel));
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

bool aux_switch_get(void) {
  k_mutex_lock(&aux_state_mutex, K_FOREVER);
  bool enabled = aux_enabled;
  k_mutex_unlock(&aux_state_mutex);

  return enabled;
}

static K_THREAD_STACK_DEFINE(monitor_stack, MONITOR_STACK_SIZE);
static struct k_thread monitor_thread_data;

int channel_manager_init(void) {
  int ret = gpio_pin_configure_dt(&switch_aux, GPIO_OUTPUT_INACTIVE);
  if (ret < 0) {
    LOG_ERR("Failed to configure aux switch");
    return ret;
  }

  /* Initial LED state: all channels and aux disabled (blue) */
  leds_set_color(CHANNEL_A, LED_COLOR_BLUE);
  leds_set_color(CHANNEL_B, LED_COLOR_BLUE);
  leds_set_color(2, LED_COLOR_BLUE); /* Aux channel */

  /* Initialize both channels to safe defaults */
  ldo_set_voltage(CHANNEL_A, 0.0f);
  ldo_set_ilim(CHANNEL_A, 0.0f);
  ldo_set_voltage(CHANNEL_B, 0.0f);
  ldo_set_ilim(CHANNEL_B, 0.0f);

  k_thread_create(&monitor_thread_data, monitor_stack, K_THREAD_STACK_SIZEOF(monitor_stack), monitoring_thread, NULL,
                  NULL, NULL, MONITOR_PRIORITY, 0, K_NO_WAIT);
  k_thread_name_set(&monitor_thread_data, "monitor");
  LOG_INF("Monitoring thread created");

  return 0;
}
