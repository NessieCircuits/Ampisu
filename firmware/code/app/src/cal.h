/*
 * Calibration data
 *
 * Every analog path of a channel is modelled as a straight line,
 * y = gain * x + offset:
 *
 *   vset    output voltage [V]       -> voltage DAC code
 *   iset    current limit [A]        -> current limit DAC code
 *   vsense  voltage ADC code         -> output voltage [V]
 *   isense  current ADC code         -> output current [A]
 *
 * The current sense difference amplifier sits at the preregulator voltage
 * (common mode), and resistor mismatch leaks part of it into the reading.
 * The current therefore gets an extra term proportional to the commanded
 * preregulator voltage:
 *
 *   I = isense.gain * code + isense.offset + isense_prereg * V_prereg
 *
 * Without stored calibration, each line is derived from the nominal
 * component values on the schematic. Calibration is fitted on the host
 * and only stored/applied here.
 */

#ifndef CAL_H_
#define CAL_H_

#include <stdbool.h>
#include <stdint.h>
#include "channel.h"

struct cal_line {
  float gain;
  float offset;
};

struct cal_channel {
  struct cal_line vset;
  struct cal_line iset;
  struct cal_line vsense;
  struct cal_line isense;
  float isense_prereg; /* A per V of preregulator voltage */
};

/**
 * @brief Load calibration from flash, falling back to nominal values
 *
 * Must be called before the LDO control or measurement modules convert
 * any values. A missing or invalid record is not an error.
 *
 * @return 0 on success (including fallback), negative error code if the
 *         settings storage could not be initialized
 */
int cal_init(void);

/** @brief Active calibration of a channel (never NULL for a valid channel) */
const struct cal_channel* cal_get(channel_t channel);

/** @brief Nominal (uncalibrated) lines derived from the schematic */
void cal_nominal(struct cal_channel* out);

/**
 * @brief Check a calibration against the nominal one
 *
 * Rejects non-finite values and gains/offsets too far from nominal to be a
 * plausible fit, so a botched calibration can't drive the outputs to
 * unexpected levels.
 */
bool cal_is_plausible(const struct cal_channel* cal);

/**
 * @brief Replace a channel's active calibration (RAM only, see cal_save)
 *
 * @return 0 on success, -EINVAL if the channel or values are invalid
 */
int cal_set(channel_t channel, const struct cal_channel* cal);

/** @brief Reset all channels' active calibration to nominal (RAM only) */
void cal_reset(void);

/**
 * @brief Persist the active calibration of all channels to flash
 *
 * @param timestamp Calibration time (Unix seconds, supplied by the host)
 * @return 0 on success, negative error code on failure
 */
int cal_save(uint32_t timestamp);

/** @brief Whether the active calibration was loaded from / saved to flash */
bool cal_is_stored(void);

/** @brief Unix time of the stored calibration, 0 if none */
uint32_t cal_timestamp(void);

/** @brief Apply a calibration line */
static inline float cal_apply(const struct cal_line* line, float x) {
  return line->gain * x + line->offset;
}

/** @brief Convert a current ADC code, including the preregulator term */
static inline float cal_current(const struct cal_channel* cal, float code, float v_prereg) {
  return cal_apply(&cal->isense, code) + cal->isense_prereg * v_prereg;
}

#endif /* CAL_H_ */
