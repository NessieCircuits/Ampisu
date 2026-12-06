# Ampisu

A pocket-sized, USB-powered lab power supply with three galvanically isolated outputs, analog current limiting and low-noise linear post-regulation. Control it from a web interface, SCPI or Python, or let it run standalone.

Crowdfunding on Crowd Supply: [crowdsupply.com/nessie-circuits/ampisu](https://www.crowdsupply.com/nessie-circuits/ampisu)

## Specifications

- **Outputs:** two programmable channels, 0–7.5 V, up to 500 mA each, plus one auxiliary channel, 3.3 V, up to 100 mA
- **Combining channels:** parallel up to 1 A; series up to 15 V or ±7.5 V
- **Isolation:** full galvanic isolation between the USB host and every output
- **Resolution:** 10 mV / 1 mA, with voltage and current measured on both programmable channels
- **Ripple:** 8 mV RMS, 39 mV peak-to-peak
- **Load regulation:** < 1 %
- **Protection:** ESD, reverse current, overcurrent, overvoltage
- **Input:** any USB Type-A or Type-C port
- **Size:** 62 × 62 × 20 mm, 100 g

## Schematic

The latest schematic is built automatically from `main`: [ampisu-schematic.pdf](https://nessiecircuits.github.io/Ampisu/ampisu-schematic.pdf)

## Repository layout

| Directory      | Contents                    |
|----------------|-----------------------------|
| `electronics/` | KiCad schematics and PCB    |
| `firmware/`    | RP2040 firmware             |

## License

Hardware is licensed under CERN-OHL-W-2.0, firmware under MIT. See [LICENSE.md](LICENSE.md) for details.
