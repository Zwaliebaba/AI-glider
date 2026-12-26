#!/usr/bin/env python3
"""Checks pins.csv against the pin data of both processors.

    python3 check_pins.py <folder of the unpacked stm32-metapac crate>

The data is https://crates.io/crates/stm32-metapac, version 21.0.0, derived from ST's files.
Checks that every pin exists, is used once and supports its function, and that everything except
the picture card also fits the smaller STM32N657Z0 of the 35 x 22 mm board.
"""
import csv
import pathlib
import re
import sys


def load(crate, chip):
    """Returns the pins of a chip and the set of (peripheral, signal, pin) that it supports."""
    chips = pathlib.Path(crate, "src", "chips")
    shared = re.search(r"metadata_\d+", (chips / chip / "metadata.rs").read_text()).group(0)
    text = (chips / (shared + ".rs")).read_text()
    signals = set()
    for block in re.split(r"\n    Peripheral \{\n", text)[1:]:
        name = re.search(r'name: "([^"]+)"', block).group(1)
        for pin, signal in re.findall(r'PeripheralPin \{\s*pin: "([^"]+)",\s*signal: "([^"]+)"', block):
            signals.add((name, signal, pin))
    return set(re.findall(r'Pin \{ name: "(\w+)" \}', text)), signals


def main():
    with open(pathlib.Path(__file__).with_name("pins.csv"), encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    data = {name: load(sys.argv[1], name.lower()) for name in ("STM32H743ZI", "STM32N657I0", "STM32N657Z0")}
    errors, seen = [], set()
    for row in rows:
        chip, pin, function = row["Processor"], row["Pin"], row["Function"]
        if (chip, pin) in seen:
            errors.append(f"{chip} {pin} is used twice")
        seen.add((chip, pin))
        targets = [chip]
        if chip == "STM32N657I0" and "test board only" not in row["Connected to"]:
            targets.append("STM32N657Z0")
        for target in targets:
            pins, signals = data[target]
            if pin not in pins:
                errors.append(f"{target} has no {pin}")
            elif function != "GPIO" and (*function.split(), pin) not in signals:
                errors.append(f"{target} {pin} cannot be {function}")
    print("\n".join(errors) or f"{len(rows)} pins are correct")
    return bool(errors)


if __name__ == "__main__":
    sys.exit(main())
