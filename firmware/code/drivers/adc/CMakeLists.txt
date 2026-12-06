# Copyright (c) 2021 Nordic Semiconductor ASA
# SPDX-License-Identifier: Apache-2.0

zephyr_library()
zephyr_library_sources_ifdef(CONFIG_ADC_ADS7142 adc_ads7142.c)
zephyr_library_include_directories(${ZEPHYR_BASE}/drivers/adc)
