/*
 * Power-on state, stored as one settings entry ("pon/state")
 */

#include "pon.h"

#include <errno.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/settings/settings.h>

#include "channel_manager.h"

LOG_MODULE_REGISTER(pon, CONFIG_LOG_DEFAULT_LEVEL);

#define PON_KEY "pon/state"

/* Same limits as the LDO control (ldo_control.c) */
#define PON_VOLTAGE_MAX_V 7.5f
#define PON_CURRENT_MAX_A 0.5f

/* Stored layout; bump the version when it changes */
#define PON_RECORD_VERSION 1

struct pon_record {
  uint32_t version;
  struct {
    float voltage;
    float current;
    uint8_t enabled;
    uint8_t reserved[3];
  } channel[CHANNEL_MAX];
  uint8_t enabled;
  uint8_t aux_enabled;
  uint8_t reserved[2];
};

static struct pon_state current; /* zero-initialized: disabled, 0 V, 0 A, aux off */
static K_MUTEX_DEFINE(pon_mutex);

static bool state_valid(const struct pon_state* state) {
  for (int ch = 0; ch < CHANNEL_MAX; ch++) {
    const struct pon_channel* pc = &state->channel[ch];

    /* Written so that NaN fails too */
    if (!(pc->voltage >= 0.0f && pc->voltage <= PON_VOLTAGE_MAX_V) ||
        !(pc->current >= 0.0f && pc->current <= PON_CURRENT_MAX_A)) {
      return false;
    }
  }
  return true;
}

static int pon_settings_set(const char* key, size_t len, settings_read_cb read_cb, void* cb_arg) {
  struct pon_record record;
  struct pon_state state;
  ssize_t ret;

  if (strcmp(key, "state") != 0) {
    return -ENOENT;
  }
  if (len != sizeof(record)) {
    LOG_WRN("Ignoring power-on state: size %u, expected %u", len, sizeof(record));
    return 0;
  }
  ret = read_cb(cb_arg, &record, sizeof(record));
  if (ret != sizeof(record)) {
    return ret < 0 ? (int)ret : -EIO;
  }
  if (record.version != PON_RECORD_VERSION) {
    LOG_WRN("Ignoring power-on state: version %u, expected %u", record.version, PON_RECORD_VERSION);
    return 0;
  }

  state.enabled = record.enabled != 0;
  state.aux_enabled = record.aux_enabled != 0;
  for (int ch = 0; ch < CHANNEL_MAX; ch++) {
    state.channel[ch].voltage = record.channel[ch].voltage;
    state.channel[ch].current = record.channel[ch].current;
    state.channel[ch].enabled = record.channel[ch].enabled != 0;
  }
  if (!state_valid(&state)) {
    LOG_WRN("Ignoring power-on state: setpoint out of range");
    return 0;
  }
  current = state;
  return 0;
}

SETTINGS_STATIC_HANDLER_DEFINE(pon, "pon", NULL, pon_settings_set, NULL, NULL);

int pon_init(void) {
  int ret = settings_subsys_init();

  if (ret) {
    LOG_ERR("Settings storage unavailable (err %d)", ret);
    return ret;
  }
  ret = settings_load_subtree("pon");
  if (ret) {
    LOG_ERR("Loading power-on state failed (err %d)", ret);
    return ret;
  }
  LOG_INF("Power-on state %s: CH1 %.3f V %.3f A %s, CH2 %.3f V %.3f A %s, aux %s",
          current.enabled ? "enabled" : "disabled", (double)current.channel[CHANNEL_A].voltage,
          (double)current.channel[CHANNEL_A].current, current.channel[CHANNEL_A].enabled ? "on" : "off",
          (double)current.channel[CHANNEL_B].voltage, (double)current.channel[CHANNEL_B].current,
          current.channel[CHANNEL_B].enabled ? "on" : "off", current.aux_enabled ? "on" : "off");
  return 0;
}

void pon_get(struct pon_state* out) {
  k_mutex_lock(&pon_mutex, K_FOREVER);
  *out = current;
  k_mutex_unlock(&pon_mutex);
}

int pon_set(const struct pon_state* state) {
  struct pon_record record = {
      .version = PON_RECORD_VERSION,
      .enabled = state->enabled ? 1 : 0,
      .aux_enabled = state->aux_enabled ? 1 : 0,
  };
  int ret;

  if (!state_valid(state)) {
    return -EINVAL;
  }
  for (int ch = 0; ch < CHANNEL_MAX; ch++) {
    record.channel[ch].voltage = state->channel[ch].voltage;
    record.channel[ch].current = state->channel[ch].current;
    record.channel[ch].enabled = state->channel[ch].enabled ? 1 : 0;
  }

  k_mutex_lock(&pon_mutex, K_FOREVER);
  ret = settings_save_one(PON_KEY, &record, sizeof(record));
  if (ret == 0) {
    current = *state;
  }
  k_mutex_unlock(&pon_mutex);

  if (ret) {
    LOG_ERR("Saving power-on state failed (err %d)", ret);
  } else {
    LOG_INF("Power-on state saved");
  }
  return ret;
}

static int first_error(int err, int ret) {
  return err != 0 ? err : ret;
}

int pon_apply(bool allow_enable) {
  struct pon_state state;
  int err = 0;

  pon_get(&state);
  for (int ch = 0; ch < CHANNEL_MAX; ch++) {
    err = first_error(err, set_channel_voltage(ch, state.channel[ch].voltage));
    err = first_error(err, set_channel_current(ch, state.channel[ch].current));
  }
  if (!allow_enable) {
    return err;
  }
  /* Let the preregulators settle at their new setpoints first */
  k_msleep(50);
  for (int ch = 0; ch < CHANNEL_MAX; ch++) {
    if (state.channel[ch].enabled) {
      err = first_error(err, enable_channel(ch));
    }
  }
  err = first_error(err, aux_switch_set(state.aux_enabled));
  return err;
}
