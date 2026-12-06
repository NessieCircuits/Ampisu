/*
 * Web UI USB drive
 *
 * Exposes a FAT12 image holding the web UI (built from web/ at compile time
 * by scripts/make_web_disk.py) as a USB mass storage LUN, so users can open
 * the control page straight from the device.
 *
 * Zephyr's MSC class cannot report write protection, so hosts mount the
 * drive writable and write OS metadata to it. Those writes go to a RAM
 * copy-on-write overlay: they succeed for the session and disappear on
 * reset, and the image in flash is never modified. The image's free space
 * is sized so that every sector a host can write without overwriting the
 * shipped files fits in the overlay.
 */

#include <errno.h>
#include <string.h>

#include <zephyr/drivers/disk.h>
#include <zephyr/init.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/usb/class/usbd_msc.h>

LOG_MODULE_REGISTER(web_disk, CONFIG_APP_LOG_LEVEL);

#define WEB_DISK_NAME "WEBUI"
#define SECTOR_SIZE 512

/* Trailing all-zero sectors are not stored; reads past the end return zeros. */
static const uint8_t image[] = {
#include "web_disk.img.inc"
};

BUILD_ASSERT(sizeof(image) % SECTOR_SIZE == 0, "web disk image must be whole sectors");

struct overlay_sector {
  uint32_t lba;
  bool used;
  uint8_t data[SECTOR_SIZE];
};

static struct overlay_sector overlay[WEB_DISK_OVERLAY_SECTORS];
static uint32_t sector_count;

static struct overlay_sector* overlay_find(uint32_t lba) {
  for (size_t i = 0; i < ARRAY_SIZE(overlay); i++) {
    if (overlay[i].used && overlay[i].lba == lba) {
      return &overlay[i];
    }
  }
  return NULL;
}

static struct overlay_sector* overlay_alloc(uint32_t lba) {
  struct overlay_sector* slot = overlay_find(lba);

  if (slot != NULL) {
    return slot;
  }

  for (size_t i = 0; i < ARRAY_SIZE(overlay); i++) {
    if (!overlay[i].used) {
      overlay[i].used = true;
      overlay[i].lba = lba;
      return &overlay[i];
    }
  }
  return NULL;
}

static bool in_range(uint32_t start_sector, uint32_t num_sector) {
  return start_sector < sector_count && num_sector <= sector_count - start_sector;
}

static int web_disk_init(struct disk_info* disk) {
  ARG_UNUSED(disk);
  return 0;
}

static int web_disk_status(struct disk_info* disk) {
  ARG_UNUSED(disk);
  return DISK_STATUS_OK;
}

static int web_disk_read(struct disk_info* disk, uint8_t* data_buf, uint32_t start_sector, uint32_t num_sector) {
  ARG_UNUSED(disk);

  if (!in_range(start_sector, num_sector)) {
    return -EIO;
  }

  for (uint32_t i = 0; i < num_sector; i++) {
    uint32_t lba = start_sector + i;
    uint8_t* out = data_buf + i * SECTOR_SIZE;
    const struct overlay_sector* slot = overlay_find(lba);

    if (slot != NULL) {
      memcpy(out, slot->data, SECTOR_SIZE);
    } else if (lba < sizeof(image) / SECTOR_SIZE) {
      memcpy(out, &image[lba * SECTOR_SIZE], SECTOR_SIZE);
    } else {
      memset(out, 0, SECTOR_SIZE);
    }
  }

  return 0;
}

static int web_disk_write(struct disk_info* disk, const uint8_t* data_buf, uint32_t start_sector,
                          uint32_t num_sector) {
  ARG_UNUSED(disk);

  if (!in_range(start_sector, num_sector)) {
    return -EIO;
  }

  for (uint32_t i = 0; i < num_sector; i++) {
    struct overlay_sector* slot = overlay_alloc(start_sector + i);

    if (slot == NULL) {
      LOG_WRN("Write overlay full, rejecting write to sector %u", start_sector + i);
      return -ENOSPC;
    }
    memcpy(slot->data, data_buf + i * SECTOR_SIZE, SECTOR_SIZE);
  }

  return 0;
}

static int web_disk_ioctl(struct disk_info* disk, uint8_t cmd, void* buff) {
  ARG_UNUSED(disk);

  switch (cmd) {
    case DISK_IOCTL_CTRL_SYNC:
    case DISK_IOCTL_CTRL_INIT:
    case DISK_IOCTL_CTRL_DEINIT:
      return 0;
    case DISK_IOCTL_GET_SECTOR_COUNT:
      *(uint32_t*)buff = sector_count;
      return 0;
    case DISK_IOCTL_GET_SECTOR_SIZE:
      *(uint32_t*)buff = SECTOR_SIZE;
      return 0;
    case DISK_IOCTL_GET_ERASE_BLOCK_SZ:
      *(uint32_t*)buff = 1;
      return 0;
    default:
      return -EINVAL;
  }
}

static const struct disk_operations web_disk_ops = {
    .init = web_disk_init,
    .status = web_disk_status,
    .read = web_disk_read,
    .write = web_disk_write,
    .ioctl = web_disk_ioctl,
};

static struct disk_info web_disk_info = {
    .name = WEB_DISK_NAME,
    .ops = &web_disk_ops,
};

static int web_disk_register(void) {
  /* The volume's size lives in its boot sector (FAT12: 16-bit total sectors) */
  sector_count = sys_get_le16(&image[19]);

  if (sector_count < sizeof(image) / SECTOR_SIZE || image[510] != 0x55 || image[511] != 0xAA) {
    LOG_ERR("Invalid web disk image");
    return -EINVAL;
  }

  return disk_access_register(&web_disk_info);
}

SYS_INIT(web_disk_register, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);

USBD_DEFINE_MSC_LUN(web, WEB_DISK_NAME, "Nessie", "Ampisu Web UI", "0.1");
