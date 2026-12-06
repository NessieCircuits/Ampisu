#!/usr/bin/env python3
"""
Build the FAT12 disk image the device exposes as a USB drive.

The image holds the given files (the web UI) in its root directory. Its free
space is sized so that every sector a host can write without overwriting the
shipped files - boot sector, FATs, root directory and all free clusters -
fits in the device's RAM copy-on-write overlay (see web_disk.c). Host
writes such as OS metadata therefore always succeed for the session.

Trailing all-zero sectors are left out of the output; the device serves
zeros past the end of the stored image.
"""

import argparse
import math
import os
import struct
import time
import zlib

SECTOR_SIZE = 512
RESERVED_SECTORS = 1
NUM_FATS = 2
ROOT_ENTRIES = 224  # Standard floppy value: room for host metadata entries
ROOT_DIR_SECTORS = ROOT_ENTRIES * 32 // SECTOR_SIZE
MAX_FAT12_CLUSTERS = 4084

ATTR_ARCHIVE = 0x20
ATTR_VOLUME_ID = 0x08
ATTR_LFN = 0x0F
NTRES_LOWER_BASE = 0x08
NTRES_LOWER_EXT = 0x10

SHORT_NAME_CHARS = set("ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789!#$%&'()-@^_`{}~")


def fat_datetime(timestamp):
    t = time.localtime(timestamp)
    date = ((max(t.tm_year, 1980) - 1980) << 9) | (t.tm_mon << 5) | t.tm_mday
    clock = (t.tm_hour << 11) | (t.tm_min << 5) | (t.tm_sec // 2)
    return date, clock


def lfn_checksum(short_name):
    checksum = 0
    for byte in short_name:
        checksum = (((checksum & 1) << 7) | (checksum >> 1)) + byte & 0xFF
    return checksum


def short_name_for(name, index):
    """Return (11-byte short name, NTRes case flags, needs_lfn) for `name`."""
    base, _, ext = name.rpartition(".") if "." in name else (name, "", "")
    if not base:
        base, ext = name, ""

    fits = (
        1 <= len(base) <= 8
        and len(ext) <= 3
        and all(c in SHORT_NAME_CHARS for c in (base + ext).upper())
        and base in (base.lower(), base.upper())
        and ext in (ext.lower(), ext.upper())
    )
    if fits:
        flags = 0
        if base.lower() == base and base.upper() != base:
            flags |= NTRES_LOWER_BASE
        if ext.lower() == ext and ext.upper() != ext:
            flags |= NTRES_LOWER_EXT
        short = base.upper().ljust(8) + ext.upper().ljust(3)
        return short.encode("ascii"), flags, False

    clean_base = "".join(c for c in base.upper() if c in SHORT_NAME_CHARS)[:6] or "FILE"
    clean_ext = "".join(c for c in ext.upper() if c in SHORT_NAME_CHARS)[:3]
    short = f"{clean_base}~{index}".ljust(8) + clean_ext.ljust(3)
    return short.encode("ascii"), 0, True


def lfn_entries(name, checksum):
    chars = [ord(c) for c in name] + [0x0000]
    chars += [0xFFFF] * (-len(chars) % 13)
    parts = [chars[i:i + 13] for i in range(0, len(chars), 13)]
    entries = []
    for seq, part in enumerate(parts, start=1):
        order = seq | (0x40 if seq == len(parts) else 0)
        entries.append(
            struct.pack("<B10sBBB12sH4s",
                        order,
                        struct.pack("<5H", *part[0:5]),
                        ATTR_LFN, 0, checksum,
                        struct.pack("<6H", *part[5:11]),
                        0,
                        struct.pack("<2H", *part[11:13])))
    return list(reversed(entries))


def dir_entry(short_name, attr, ntres, cluster, size, timestamp):
    date, clock = fat_datetime(timestamp)
    return struct.pack("<11sBBBHHHHHHHI",
                       short_name, attr, ntres, 0, clock, date, date, 0,
                       clock, date, cluster, size)


def build_image(files, label, overlay_sectors):
    file_clusters = [math.ceil(len(data) / SECTOR_SIZE) for _, data, _ in files]
    used_clusters = sum(file_clusters)

    # FAT size depends on the cluster count, which depends on the free space,
    # which depends on the FAT size: iterate until stable.
    fat_sectors = 1
    while True:
        metadata_sectors = RESERVED_SECTORS + NUM_FATS * fat_sectors + ROOT_DIR_SECTORS
        free_clusters = overlay_sectors - metadata_sectors
        if free_clusters < 0:
            raise SystemExit("overlay too small for the filesystem metadata")
        total_clusters = used_clusters + free_clusters
        needed = math.ceil((total_clusters + 2) * 3 / 2 / SECTOR_SIZE)
        if needed == fat_sectors:
            break
        fat_sectors = needed

    if total_clusters > MAX_FAT12_CLUSTERS:
        raise SystemExit("files too large for a FAT12 volume")

    total_sectors = metadata_sectors + total_clusters
    data_start = metadata_sectors

    boot = bytearray(SECTOR_SIZE)
    volume_id = zlib.crc32(b"".join(data for _, data, _ in files))
    boot[0:62] = struct.pack("<3s8sHBHBHHBHHHIIBBBI11s8s",
                             b"\xEB\x3C\x90", b"MSWIN4.1", SECTOR_SIZE, 1,
                             RESERVED_SECTORS, NUM_FATS, ROOT_ENTRIES,
                             total_sectors, 0xF8, fat_sectors, 32, 2, 0, 0,
                             0x80, 0, 0x29, volume_id,
                             label.upper().ljust(11).encode("ascii"),
                             b"FAT12   ")
    boot[510:512] = b"\x55\xAA"

    fat_entries = [0xFF8, 0xFFF]
    root = bytearray()
    root += dir_entry(label.upper().ljust(11).encode("ascii"), ATTR_VOLUME_ID, 0, 0, 0,
                      max(ts for _, _, ts in files))

    next_cluster = 2
    for index, ((name, data, ts), clusters) in enumerate(zip(files, file_clusters), start=1):
        short, ntres, needs_lfn = short_name_for(name, index)
        if needs_lfn:
            for entry in lfn_entries(name, lfn_checksum(short)):
                root += entry
        first = next_cluster if data else 0
        root += dir_entry(short, ATTR_ARCHIVE, ntres, first, len(data), ts)
        for i in range(clusters):
            fat_entries.append(next_cluster + i + 1 if i < clusters - 1 else 0xFFF)
        next_cluster += clusters

    if len(root) > ROOT_DIR_SECTORS * SECTOR_SIZE:
        raise SystemExit("too many files for the root directory")

    fat = bytearray(fat_sectors * SECTOR_SIZE)
    for i in range(0, len(fat_entries), 2):
        a = fat_entries[i]
        b = fat_entries[i + 1] if i + 1 < len(fat_entries) else 0
        offset = i * 3 // 2
        fat[offset:offset + 3] = bytes([a & 0xFF, (a >> 8) | ((b & 0x0F) << 4), b >> 4])

    image = bytearray(total_sectors * SECTOR_SIZE)
    image[0:SECTOR_SIZE] = boot
    for n in range(NUM_FATS):
        start = (RESERVED_SECTORS + n * fat_sectors) * SECTOR_SIZE
        image[start:start + len(fat)] = fat
    root_start = (RESERVED_SECTORS + NUM_FATS * fat_sectors) * SECTOR_SIZE
    image[root_start:root_start + len(root)] = root

    cluster = 2
    for (_, data, _), clusters in zip(files, file_clusters):
        start = (data_start + cluster - 2) * SECTOR_SIZE
        image[start:start + len(data)] = data
        cluster += clusters

    return image


def trim_zero_sectors(image):
    end = len(image)
    while end > SECTOR_SIZE and not any(image[end - SECTOR_SIZE:end]):
        end -= SECTOR_SIZE
    return image[:end]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True, help="Output image file")
    parser.add_argument("--label", default="AMPISU", help="Volume label (max 11 chars)")
    parser.add_argument("--overlay-sectors", type=int, required=True,
                        help="Size of the device's RAM write overlay, in sectors")
    parser.add_argument("--full", action="store_true",
                        help="Write the full-size image instead of trimming trailing zeros")
    parser.add_argument("files", nargs="+", help="Files to place in the root directory")
    args = parser.parse_args()

    if len(args.label) > 11:
        raise SystemExit("volume label must be at most 11 characters")

    files = []
    for path in args.files:
        with open(path, "rb") as f:
            files.append((os.path.basename(path), f.read(), os.path.getmtime(path)))

    image = build_image(files, args.label, args.overlay_sectors)
    if not args.full:
        image = trim_zero_sectors(image)

    with open(args.output, "wb") as f:
        f.write(image)


if __name__ == "__main__":
    main()
