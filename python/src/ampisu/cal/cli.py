"""ampisu-calibrate: calibrate an Ampisu against a reference meter."""

from __future__ import annotations

import argparse
import csv
import json
import sys
import time
from dataclasses import asdict
from pathlib import Path
from typing import List

from .procedure import CalibrationError, ChannelResult, FixtureConfig, Tolerances, calibrate_channel


def _parse_args(argv: List[str]) -> argparse.Namespace:
    p = argparse.ArgumentParser(
        prog="ampisu-calibrate",
        description=(
            "Calibrate an Ampisu's output and sense paths against a Fluke 8845A. "
            "Wire the load resistor from Out+ to the meter's 10 A input, the meter's COM to Out-, "
            "and the meter's V input to Out+ (at the Ampisu's terminals)."
        ),
    )
    p.add_argument("--meter", help='VISA resource of the meter, e.g. "ASRL/dev/ttyUSB0::INSTR" or "ASRL3::INSTR"')
    p.add_argument("--meter-baud", type=int, default=9600, help="meter RS-232 baud rate (default: 9600)")
    p.add_argument("--current-range", type=float, default=1.0, help="meter current range in A (default: 1, 10 A jack)")
    p.add_argument("--nplc", type=float, default=10, help="meter integration time in power line cycles (default: 10)")
    p.add_argument("--port", help="Ampisu SCPI serial port (default: auto-detect)")
    p.add_argument("--channels", type=int, nargs="+", default=[1, 2], choices=[1, 2], help="channels to calibrate")
    p.add_argument("--load-ohm", type=float, default=15.0, help="load resistor (default: 15)")
    p.add_argument("--max-current", type=float, default=0.45, help="highest load current planned, A (default: 0.45)")
    p.add_argument("--settle", type=float, default=0.5, help="settling time per point, s (default: 0.5)")
    p.add_argument("--tol-voltage", type=float, nargs=2, default=[0.1, 5.0], metavar=("PCT", "MV"),
                   help="voltage tolerance: %% of value + mV (default: 0.1 5)")
    p.add_argument("--tol-current", type=float, nargs=2, default=[0.5, 1.0], metavar=("PCT", "MA"),
                   help="current tolerance: %% of value + mA (default: 0.5 1)")
    p.add_argument("--no-save", action="store_true", help="verify but don't store the calibration")
    p.add_argument("--report-dir", type=Path, default=Path("calibration-reports"), help="where to write reports")
    p.add_argument("--simulate", action="store_true", help="run against a simulated device and meter")
    p.add_argument("--yes", action="store_true", help="don't wait for confirmation between channels")
    args = p.parse_args(argv)
    if not args.simulate and not args.meter:
        p.error("--meter is required (or use --simulate)")
    return args


def _write_reports(directory: Path, header: dict, results: List[ChannelResult]) -> None:
    directory.mkdir(parents=True, exist_ok=True)
    report = dict(header, channels=[r.to_dict() for r in results])
    (directory / "report.json").write_text(json.dumps(report, indent=2))
    for r in results:
        with open(directory / f"ch{r.channel}_samples.csv", "w", newline="") as f:
            rows = [asdict(s) for s in r.samples]
            if rows:
                writer = csv.DictWriter(f, fieldnames=list(rows[0]))
                writer.writeheader()
                writer.writerows(rows)
        with open(directory / f"ch{r.channel}_verification.csv", "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["kind", "setpoint", "meter_v", "meter_i", "measured_v", "measured_i", "errors", "passed"])
            for v in r.verification:
                writer.writerow([v.kind, v.setpoint, v.meter_v, v.meter_i, v.measured_v, v.measured_i,
                                 json.dumps(v.errors), v.passed])


def main(argv: List[str] = None) -> int:
    args = _parse_args(sys.argv[1:] if argv is None else argv)
    fixture = FixtureConfig(load_ohm=args.load_ohm, max_current=args.max_current, settle_s=args.settle)
    tolerances = Tolerances(
        voltage_rel=args.tol_voltage[0] / 100, voltage_abs=args.tol_voltage[1] / 1000,
        current_rel=args.tol_current[0] / 100, current_abs=args.tol_current[1] / 1000,
    )

    if args.simulate:
        from .sim import SimulatedAmpisu, SimulatedMeter

        psu = SimulatedAmpisu()
        meter = SimulatedMeter(psu)
        fixture.settle_s = 0.0
    else:
        from ..instrument import Ampisu
        from .meter import Fluke8845A

        psu = Ampisu(port=args.port)
        meter = Fluke8845A(args.meter, current_range=args.current_range, nplc=args.nplc, baud_rate=args.meter_baud)

    started = time.strftime("%Y%m%d-%H%M%S")
    header = {
        "device": psu.idn(),
        "serial_number": psu.serial_number,
        "meter": meter.identify(),
        "started": started,
        "fixture": asdict(fixture),
        "tolerances": asdict(tolerances),
    }
    print(f"Device: {header['device']} (serial {header['serial_number']})")
    print(f"Meter:  {header['meter']}")
    report_dir = args.report_dir / f"{header['serial_number']}-{started}"

    results: List[ChannelResult] = []
    exit_code = 0
    try:
        psu.reset()
        for channel in args.channels:
            if args.simulate:
                psu.connect_load(channel, fixture.load_ohm)
                meter.channel = channel
            elif not args.yes:
                input(f"\nConnect the fixture to CH{channel}, then press Enter...")
            try:
                result = calibrate_channel(psu, meter, channel, fixture, tolerances, save=not args.no_save)
            except CalibrationError as exc:
                print(f"CH{channel}: calibration failed: {exc}")
                exit_code = 1
                continue
            results.append(result)
            status = "PASS" if result.passed else "FAIL"
            saved = " (saved)" if result.saved else (" (not saved)" if result.passed else " (previous calibration kept)")
            print(f"CH{channel}: {status}{saved}")
            if not result.passed:
                exit_code = 1
    except KeyboardInterrupt:
        print("\nInterrupted: outputs are off, previous calibration kept for unfinished channels")
        exit_code = 130
    finally:
        try:
            psu.reset()
        finally:
            meter.close()
            psu.close()
        if results:
            _write_reports(report_dir, header, results)
            print(f"Report: {report_dir}")
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
