# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(google_fmdn)

FILE(GLOB app_sources src/*.c)
target_sources(app PRIVATE ${app_sources})

# Web UI USB drive: pack the web UI into a FAT image and embed it in the
# firmware (served by src/web_disk.c). The overlay size is shared with the
# image generator, which sizes the volume's free space to fit in it.
set(WEB_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../../web)
set(WEB_FILES ${WEB_DIR}/index.html ${WEB_DIR}/style.css)
set(WEB_DISK_OVERLAY_SECTORS 64)
set(WEB_DISK_IMAGE ${CMAKE_CURRENT_BINARY_DIR}/web_disk.img)

add_custom_command(
  OUTPUT ${WEB_DISK_IMAGE}
  COMMAND ${PYTHON_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/scripts/make_web_disk.py
          --overlay-sectors ${WEB_DISK_OVERLAY_SECTORS}
          --output ${WEB_DISK_IMAGE}
          ${WEB_FILES}
  DEPENDS ${WEB_FILES} ${CMAKE_CURRENT_SOURCE_DIR}/scripts/make_web_disk.py
)
generate_inc_file_for_target(app ${WEB_DISK_IMAGE} ${ZEPHYR_BINARY_DIR}/include/generated/web_disk.img.inc)
target_compile_definitions(app PRIVATE WEB_DISK_OVERLAY_SECTORS=${WEB_DISK_OVERLAY_SECTORS})
