/*
 * Calibration data: nominal model, plausibility checks and persistence
 *
 * Persistence: one NVS entry on its own partition (cal_partition), separate
 * from user settings so nothing done to those can touch the calibration.
 * NVS keeps the previous entry valid until a new one is fully written, so a
 * power loss during a save keeps the old calibration. Every save is read
 * back and compared.
 *
 * Firmware built before the move to NVS stored the record in a custom
 * two-slot format on the same flash area; cal_init() converts it once.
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
#include <zephyr/drivers/flash.h>
#include <zephyr/kvss/nvs.h>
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

/* NVS entry; bump the version when the layout or meaning changes */
#define CAL_NVS_ID 1
#define CAL_RECORD_VERSION 2

struct cal_record {
  uint32_t version;
  uint32_t timestamp;
  struct cal_channel channel[CHANNEL_MAX];
  uint32_t crc; /* CRC-32 (IEEE) over all preceding fields */
};

/* Pre-NVS format: whole-page records in two 4 KiB slots */
#define LEGACY_MAGIC 0x4C414341u /* "ACAL" */
#define LEGACY_VERSION 1
#define LEGACY_SLOT_SIZE 4096
#define LEGACY_SLOTS 2

struct legacy_record {
  uint32_t magic;
  uint32_t version;
  uint32_t sequence;
  uint32_t timestamp;
  struct cal_channel channel[CHANNEL_MAX];
  uint32_t crc;
};

static struct cal_channel active[CHANNEL_MAX];
static uint32_t stored_timestamp;
static bool stored;
static struct nvs_fs nvs;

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

static bool channels_plausible(const struct cal_channel channel[CHANNEL_MAX], const char* what) {
  for (int ch = 0; ch < CHANNEL_MAX; ch++) {
    if (!cal_is_plausible(&channel[ch])) {
      LOG_WRN("Ignoring %s: CH%d implausible", what, channel_to_number(ch));
      return false;
    }
  }
  return true;
}

/*
 * Look for a calibration in the pre-NVS format (newest valid slot wins).
 * Must run before NVS is mounted on the area. An NVS entry can't be mistaken
 * for it: NVS data starts with our record's version field (2), never the
 * legacy magic.
 */
static bool find_legacy_record(const struct flash_area* fa, struct legacy_record* out) {
  struct legacy_record record;
  bool found = false;

  for (int slot = 0; slot < LEGACY_SLOTS; slot++) {
    if (flash_area_read(fa, slot * LEGACY_SLOT_SIZE, &record, sizeof(record)) != 0 ||
        record.magic != LEGACY_MAGIC || record.version != LEGACY_VERSION ||
        record.crc != crc32_ieee((const uint8_t*)&record, offsetof(struct legacy_record, crc)) ||
        !channels_plausible(record.channel, "legacy calibration")) {
      continue;
    }
    /* Sequence comparison is wrap-safe */
    if (!found || (int32_t)(record.sequence - out->sequence) > 0) {
      *out = record;
      found = true;
    }
  }
  return found;
}

static int mount_nvs(const struct flash_area* fa) {
  struct flash_pages_info page;
  int ret;

  nvs.flash_device = flash_area_get_device(fa);
  if (!device_is_ready(nvs.flash_device)) {
    return -ENODEV;
  }
  nvs.offset = fa->fa_off;
  ret = flash_get_page_info_by_offs(nvs.flash_device, nvs.offset, &page);
  if (ret) {
    return ret;
  }
  nvs.sector_size = page.size;
  nvs.sector_count = fa->fa_size / page.size;
  return nvs_mount(&nvs);
}

/* Write the active calibration and verify it by reading it back */
static int write_record(uint32_t timestamp) {
  struct cal_record record = {.version = CAL_RECORD_VERSION, .timestamp = timestamp};
  struct cal_record readback;
  ssize_t len;

  memcpy(record.channel, active, sizeof(active));
  record.crc = record_crc(&record);

  len = nvs_write(&nvs, CAL_NVS_ID, &record, sizeof(record));
  if (len < 0) {
    return (int)len;
  }
  /* 0 means an identical entry is already stored */
  len = nvs_read(&nvs, CAL_NVS_ID, &readback, sizeof(readback));
  if (len != sizeof(readback) || memcmp(&readback, &record, sizeof(record)) != 0) {
    return -EIO;
  }
  return 0;
}

int cal_init(void) {
  const struct flash_area* fa;
  struct legacy_record legacy;
  struct cal_record record;
  bool have_legacy;
  ssize_t len;
  int ret;

  cal_reset();

  ret = flash_area_open(PARTITION_ID(cal_partition), &fa);
  if (ret) {
    LOG_ERR("Calibration storage unavailable (err %d), using nominal values", ret);
    return ret;
  }

  have_legacy = find_legacy_record(fa, &legacy);
  if (have_legacy) {
    /* Clear the old format so NVS starts on an empty area */
    LOG_INF("Converting calibration from the pre-NVS format (timestamp %u)", legacy.timestamp);
    ret = flash_area_erase(fa, 0, fa->fa_size);
    if (ret) {
      LOG_ERR("Erasing old calibration area failed (err %d)", ret);
    }
  }

  ret = mount_nvs(fa);
  flash_area_close(fa);
  if (ret) {
    LOG_ERR("Mounting calibration NVS failed (err %d), using nominal values", ret);
    return ret;
  }

  if (have_legacy) {
    memcpy(active, legacy.channel, sizeof(active));
    ret = write_record(legacy.timestamp);
    if (ret) {
      /* Still use it for this session; the next boot can't retry (erased) */
      LOG_ERR("Saving converted calibration failed (err %d)", ret);
      return ret;
    }
    stored_timestamp = legacy.timestamp;
    stored = true;
    LOG_INF("Calibration converted (timestamp %u)", stored_timestamp);
    return 0;
  }

  len = nvs_read(&nvs, CAL_NVS_ID, &record, sizeof(record));
  if (len == -ENOENT) {
    LOG_WRN("Device not calibrated, using nominal values");
    return 0;
  }
  if (len != sizeof(record)) {
    LOG_WRN("Ignoring stored calibration: size %d, expected %u", (int)len, sizeof(record));
    return 0;
  }
  if (record.version != CAL_RECORD_VERSION) {
    LOG_WRN("Ignoring stored calibration: version %u, expected %u", record.version, CAL_RECORD_VERSION);
    return 0;
  }
  if (record.crc != record_crc(&record)) {
    LOG_WRN("Ignoring stored calibration: CRC mismatch");
    return 0;
  }
  if (!channels_plausible(record.channel, "stored calibration")) {
    return 0;
  }

  memcpy(active, record.channel, sizeof(active));
  stored_timestamp = record.timestamp;
  stored = true;
  LOG_INF("Calibration loaded (timestamp %u)", stored_timestamp);
  return 0;
}

int cal_save(uint32_t timestamp) {
  int ret;

  if (!nvs.ready) {
    return -ENODEV;
  }
  ret = write_record(timestamp);
  if (ret) {
    LOG_ERR("Saving calibration failed (err %d)", ret);
    return ret;
  }
  stored_timestamp = timestamp;
  stored = true;
  LOG_INF("Calibration saved (timestamp %u)", timestamp);
  return 0;
}
