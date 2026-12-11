"""Run by a driver's OWN interpreter (`uv run --project <driver> --frozen python -I discovery_probe.py --package <pkg>`):
the device patterns its discovery claims, as one JSON line on stdout, or `null` when it declares no MATCHES.

Stdlib only and nothing of robot_drivers: it runs in the driver's env. Importing a driver's `discovery` module is passive by
that module's own contract (it reads sysfs files when called, never on import); this only reads two names:

- `MATCHES`: robot_msgs `DeviceAddress` patterns (written out as their `address_key`; strings are kept as they are);
- `MATCH_STRINGS` (optional): `{pattern: (substring, ...)}`, USB strings the driver also checks.

WHY both places (`<pkg>.discovery`, then `<pkg>`): driver_moteus keeps MATCHES in its discovery module, driver_computer and
driver_obsbot export it from the package (robot_drivers registry.check compares it with robot-driver.toml).
"""

import argparse
import importlib
import json
import sys


def _key(address) -> str:
    if isinstance(address, str):
        return address
    from robot_msgs.control import address_key  # the driver's env has robot_msgs: its MATCHES are made of it

    return address_key(address)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--package", required=True)
    parser.add_argument("--path", action="append", default=[], help="put this folder first on sys.path (tests)")
    args = parser.parse_args()
    sys.path[:0] = args.path
    try:
        source = importlib.import_module(f"{args.package}.discovery")
    except ModuleNotFoundError as missing:
        if missing.name != f"{args.package}.discovery":
            raise
        source = None
    if source is None or not hasattr(source, "MATCHES"):
        source = importlib.import_module(args.package)
    if not hasattr(source, "MATCHES"):
        print("null")
        return 0
    strings = getattr(source, "MATCH_STRINGS", {}) or {}
    print(json.dumps({"patterns": [_key(pattern) for pattern in source.MATCHES],
                      "strings": {_key(pattern): [str(text) for text in texts] for pattern, texts in strings.items()}}))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
