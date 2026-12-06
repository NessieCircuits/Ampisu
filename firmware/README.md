# PortSupply

## Build Instructions

Follow these steps to set up and build the firmware:

1. Create a Python virtual environment:
   ```bash
   virtualenv .venv
   ```

2. Activate the virtual environment:
   ```bash
   source .venv/bin/activate
   ```

3. Initialize the west workspace:
   ```bash
   west init -l code
   ```

4. Update west dependencies:
   ```bash
   west update --narrow
   ```

5. Install Python dependencies:
   ```bash
   pip install -r zephyr/scripts/requirements.txt
   ```

6. Build the app
   ```bash
   west build -b rpi_pico code/app
   ```