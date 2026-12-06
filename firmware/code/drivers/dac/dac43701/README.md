# DAC43701 Driver

Simple Zephyr driver for the Texas Instruments DAC43701 8-bit DAC.

## Features

- Power on/off control via DAC_PDN field in GENERAL_CONFIG register (0xD1)
- 8-bit DAC value setting via DAC_DATA field in DAC_DATA register (0x21)
- Standard Zephyr DAC API support

## Device Tree Binding

Add the DAC43701 to your device tree:

```dts
&i2c0 {
    dac: dac43701@48 {
        compatible = "ti,dac43701";
        reg = <0x48>;
        status = "okay";
    };
};
```

## Usage

### Standard DAC API

```c
#include <zephyr/drivers/dac.h>

const struct device *dac = DEVICE_DT_GET(DT_NODELABEL(dac));

/* Configure channel */
struct dac_channel_cfg cfg = {
    .channel_id = 0,
    .resolution = 8,
};
dac_channel_setup(dac, &cfg);

/* Set DAC value (0-255) */
dac_write_value(dac, 0, 128);  /* Set to mid-scale */
```

### Power Control

```c
#include "dac43701.h"

/* Power on (normal operation) */
dac43701_set_power_mode(dac, DAC43701_POWER_NORMAL);

/* Power down with 1k to GND */
dac43701_set_power_mode(dac, DAC43701_POWER_1K);

/* Power down with Hi-Z output */
dac43701_set_power_mode(dac, DAC43701_POWER_HIZ);
```

## Register Details

- **GENERAL_CONFIG (0xD1)**: Bits [4:3] control power down mode
  - 0b00: Normal operation
  - 0b01: Power down with 1kOhm to GND
  - 0b10: Power down with Hi-Z output

- **DAC_DATA (0x21)**: Bits [11:4] contain the 8-bit DAC value
  - Valid range: 0-255
  - LSB alignment: Value is shifted left by 4 bits
