/*
 * Calibration data: nominal model, plausibility checks and persistence
 *
 * Persistence: the record is one 256-byte flash page, written alternately
 * to the first two sectors of storage_partition. Each copy carries a
 * sequence number and CRC; the newest valid copy wins, so a power loss
 * during a save keeps the previous calibration.
 *
 * Records are written as whole, page-aligned pages on purpose: the RP2040
 * flash driver's partial-page write path (used for writes smaller than a
 * page, e.g. by NVS) silently writes nothing on this hardware, while
 * full-page programming via the boot ROM works. Every write is read back
 * and compared.
 */

#include "cal.h"

#include <errno.h>
#include <stddef.h>
#include <math.h>
#include <string.h>
#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/crc.h>
#include <zephyr/storage/flash_map.h>

LOG_MODULE_REGISTER(cal, CONFIG_LOG_DEFAULT_LEVEL);

/*
 * Nominal hardware model (see electronics/output_stage.kicad_sch)
 */

/* 12-bit DAC (MCP47CVD22) and ADC (ADS7142) */
#define DAC_MAX_CODE 4095.0f
#define DAC_VREF_V 3.3f
#define ADC_CODES 4096.0f
#define ADC_VREF_V (DT_PROP(DT_NODELABEL(ads7142_a), vref_millivolts) / 1000.0f)

/* Output voltage divider, shared by the regulation loop and the voltage ADC */
#define VDIV_R_TOP 510e3f
#define VDIV_R_BOTTOM 390e3f
#define VDIV_RATIO (VDIV_R_BOTTOM / (VDIV_R_TOP + VDIV_R_BOTTOM))

/* Current limit: V_dac = 649 Ohm / 100 * I_lim */
#define ILIM_V_PER_A (649.0f / 100.0f)

/* High-side current sense: 1 Ohm shunt, difference amplifier 78.7k / 12.1k */
#define ISENSE_SHUNT_OHM 1.0f
#define ISENSE_AMP_GAIN (78.7e3f / 12.1e3f)

/* Plausibility limits for a fitted calibration, relative to nominal */
#define GAIN_TOLERANCE 0.5f        /* gain within +-50 % of nominal */
#define VSET_MAX_OFFSET_CODES 200.0f
#define ISET_MAX_OFFSET_CODES 200.0f
#define VSENSE_MAX_OFFSET_V 0.5f
#define ISENSE_MAX_OFFSET_A 0.05f
#define ISENSE_MAX_PREREG_A_PER_V 0.01f

/* Stored record; bump the version when the layout or meaning changes */
#define CAL_RECORD_MAGIC 0x4C414341u /* "ACAL" */
#define CAL_RECORD_VERSION 1
#define CAL_PAGE_SIZE 256
#define CAL_SECTOR_SIZE 4096
#define CAL_SLOTS 2

struct cal_record {
  uint32_t magic;
  uint32_t version;
  uint32_t sequence;
  uint32_t timestamp;
  struct cal_channel channel[CHANNEL_MAX];
  uint32_t crc; /* CRC-32 (IEEE) over all preceding fields */
};

BUILD_ASSERT(sizeof(struct cal_record) <= CAL_PAGE_SIZE, "Calibration record must fit in one flash page");

static struct cal_channel active[CHANNEL_MAX];
static uint32_t stored_timestamp;
static uint32_t stored_sequence;
static int stored_slot = -1; /* slot holding the newest valid record, -1 if none */
static bool stored;

/* Page buffer in RAM: the flash driver reads it while XIP is off */
static uint8_t page_buf[CAL_PAGE_SIZE] __aligned(4);

static uint32_t record_crc(const struct cal_record* record) {
  return crc32_ieee((const uint8_t*)record, offsetof(struct cal_record, crc));
}

void cal_nominal(struct cal_channel* out) {
  *out = (struct cal_channel){
      .vset = {.gain = VDIV_RATIO / DAC_VREF_V * DAC_MAX_CODE, .offset = 0.0f},
      .iset = {.gain = ILIM_V_PER_A / DAC_VREF_V * DAC_MAX_CODE, .offset = 0.0f},
      .vsense = {.gain = ADC_VREF_V / ADC_CODES / VDIV_RATIO, .offset = 0.0f},
      .isense = {.gain = ADC_VREF_V / ADC_CODES / (ISENSE_AMP_GAIN * ISENSE_SHUNT_OHM), .offset = 0.0f},
      .isense_prereg = 0.0f,
  };
}

static bool line_is_plausible(const struct cal_line* line, const struct cal_line* nominal, float max_offset) {
  if (!isfinite(line->gain) || !isfinite(line->offset)) {
    return false;
  }
  if (fabsf(line->gain - nominal->gain) > GAIN_TOLERANCE * fabsf(nominal->gain)) {
    return false;
  }
  return fabsf(line->offset) <= max_offset;
}

bool cal_is_plausible(const struct cal_channel* cal) {
  struct cal_channel nominal;

  cal_nominal(&nominal);
  return line_is_plausible(&cal->vset, &nominal.vset, VSET_MAX_OFFSET_CODES) &&
         line_is_plausible(&cal->iset, &nominal.iset, ISET_MAX_OFFSET_CODES) &&
         line_is_plausible(&cal->vsense, &nominal.vsense, VSENSE_MAX_OFFSET_V) &&
         line_is_plausible(&cal->isense, &nominal.isense, ISENSE_MAX_OFFSET_A) && isfinite(cal->isense_prereg) &&
         fabsf(cal->isense_prereg) <= ISENSE_MAX_PREREG_A_PER_V;
}

const struct cal_channel* cal_get(channel_t channel) {
  return (channel < CHANNEL_MAX) ? &active[channel] : NULL;
}

int cal_set(channel_t channel, const struct cal_channel* cal) {
  if (channel >= CHANNEL_MAX || cal == NULL || !cal_is_plausible(cal)) {
    return -EINVAL;
  }
  active[channel] = *cal;
  return 0;
}

void cal_reset(void) {
  for (int ch = 0; ch < CHANNEL_MAX; ch++) {
    cal_nominal(&active[ch]);
  }
}

bool cal_is_stored(void) {
  return stored;
}

uint32_t cal_timestamp(void) {
  return stored ? stored_timestamp : 0;
}

/* Read a slot; true if it holds a valid, plausible record */
static bool read_slot(const struct flash_area* fa, int slot, struct cal_record* record) {
  if (flash_area_read(fa, slot * CAL_SECTOR_SIZE, record, sizeof(*record)) != 0) {
    return false;
  }
  if (record->magic != CAL_RECORD_MAGIC) {
    return false; /* erased or foreign data */
  }
  if (record->version != CAL_RECORD_VERSION) {
    LOG_WRN("Ignoring calibration slot %d: version %u, expected %u", slot, record->version, CAL_RECORD_VERSION);
    return false;
  }
  if (record->crc != record_crc(record)) {
    LOG_WRN("Ignoring calibration slot %d: CRC mismatch", slot);
    return false;
  }
  for (int ch = 0; ch < CHANNEL_MAX; ch++) {
    if (!cal_is_plausible(&record->channel[ch])) {
      LOG_WRN("Ignoring calibration slot %d: CH%d implausible", slot, channel_to_number(ch));
      return false;
    }
  }
  return true;
}

int cal_init(void) {
  const struct flash_area* fa;
  struct cal_record record;
  int ret;

  cal_reset();

  ret = flash_area_open(FIXED_PARTITION_ID(storage_partition), &fa);
  if (ret) {
    LOG_ERR("Calibration storage unavailable (err %d), using nominal values", ret);
    return ret;
  }

  for (int slot = 0; slot < CAL_SLOTS; slot++) {
    /* Sequence comparison is wrap-safe */
    if (read_slot(fa, slot, &record) && (!stored || (int32_t)(record.sequence - stored_sequence) > 0)) {
      memcpy(active, record.channel, sizeof(active));
      stored_timestamp = record.timestamp;
      stored_sequence = record.sequence;
      stored_slot = slot;
      stored = true;
    }
  }
  flash_area_close(fa);

  if (stored) {
    LOG_INF("Calibration loaded (slot %d, sequence %u, timestamp %u)", stored_slot, stored_sequence,
            stored_timestamp);
  } else {
    LOG_WRN("Device not calibrated, using nominal values");
  }
  return 0;
}

int cal_save(uint32_t timestamp) {
  const struct flash_area* fa;
  struct cal_record* record = (struct cal_record*)page_buf;
  int slot = (stored_slot + 1) % CAL_SLOTS; /* never overwrite the newest valid copy */
  off_t offset = slot * CAL_SECTOR_SIZE;
  int ret;

  memset(page_buf, 0xff, sizeof(page_buf));
  record->magic = CAL_RECORD_MAGIC;
  record->version = CAL_RECORD_VERSION;
  record->sequence = stored ? stored_sequence + 1 : 1;
  record->timestamp = timestamp;
  memcpy(record->channel, active, sizeof(active));
  record->crc = record_crc(record);

  ret = flash_area_open(FIXED_PARTITION_ID(storage_partition), &fa);
  if (ret) {
    return ret;
  }

  ret = flash_area_erase(fa, offset, CAL_SECTOR_SIZE);
  if (ret == 0) {
    ret = flash_area_write(fa, offset, page_buf, CAL_PAGE_SIZE);
  }
  if (ret == 0) {
    /* Verify: the flash driver has been seen to report success without writing */
    struct cal_record readback;
    if (flash_area_read(fa, offset, &readback, sizeof(readback)) != 0 ||
        memcmp(&readback, record, sizeof(readback)) != 0) {
      ret = -EIO;
    }
  }
  flash_area_close(fa);

  if (ret) {
    LOG_ERR("Saving calibration to slot %d failed (err %d)", slot, ret);
    return ret;
  }

  stored_timestamp = timestamp;
  stored_sequence = record->sequence;
  stored_slot = slot;
  stored = true;
  LOG_INF("Calibration saved (slot %d, sequence %u, timestamp %u)", slot, stored_sequence, timestamp);
  return 0;
}
