# Ampisu Firmware

Zephyr-based firmware for the Ampisu RP2040 board.

## Build Instructions

1. Create and activate a Python virtual environment:
   ```bash
   virtualenv .venv
   source .venv/bin/activate
   ```

2. Initialize the west workspace:
   ```bash
   west init -l code
   west update --narrow
   ```

3. Install Python dependencies:
   ```bash
   pip install -r zephyr/scripts/requirements.txt
   ```

4. Build the app:
   ```bash
   west build -b rpi_pico code/app
   ```

## Flashing

Put the board into bootloader mode (hold BOOTSEL while plugging in USB), then copy the firmware image:

```bash
cp build/zephyr/zephyr.uf2 /path/to/RPI-RP2/
```

## License

MIT. See [LICENSE.txt](LICENSE.txt).
