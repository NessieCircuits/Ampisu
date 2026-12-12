/*
 * Power-on state
 *
 * Setpoints applied at boot so the device can run standalone (e.g. on a
 * USB-C power supply without a host). When enabled, the channels come up
 * with the stored voltage/current and each switched on or off as stored, as
 * does the aux output. Kept with Zephyr settings (NVS backend) on storage_partition.
 */

#ifndef PON_H_
#define PON_H_

#include <stdbool.h>
#include "channel.h"

struct pon_channel {
  float voltage;
  float current;
  bool enabled;
};

struct pon_state {
  bool enabled; /* Apply at power-up; if false, the device powers up with all outputs off */
  struct pon_channel channel[CHANNEL_MAX];
  bool aux_enabled;
};

/**
 * @brief Load the stored power-on state from flash
 *
 * @return 0 on success (also if nothing is stored), negative errno if the
 *         settings storage is unavailable
 */
int pon_init(void);

/**
 * @brief Get the power-on state (defaults - disabled, 0 V, 0 A - if nothing is stored)
 */
void pon_get(struct pon_state* out);

/**
 * @brief Validate and store a new power-on state
 *
 * @return 0 on success, -EINVAL if a setpoint is out of range, negative errno
 *         on storage errors
 */
int pon_set(const struct pon_state* state);

/**
 * @brief Apply the power-on state: load the setpoints, then switch the
 *        channels and the aux output on as stored
 *
 * @param allow_enable If false, setpoints are loaded but no output is switched on
 * @return 0 on success, negative errno if a channel operation failed
 */
int pon_apply(bool allow_enable);

#endif /* PON_H_ */
