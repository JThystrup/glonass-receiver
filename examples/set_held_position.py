"""Tell the receiver where its antenna is, so it can keep time from a single satellite straight after a restart.

    python examples/set_held_position.py --port COMx --lat 49.14420 --lon 12.87890 --height 620 --sigma 5
    python examples/set_held_position.py --port COMx --clear
    python examples/set_held_position.py --port COMx                 (only show what it holds now)

--height is the ellipsoidal height in metres (the height above the WGS-84 ellipsoid, not above sea level), and --sigma
your honest 1-sigma uncertainty of the position in metres.  The receiver refuses a position its own fixes disagree
with.  The STM32 keeps a written position in its flash once it has stood for 30 s (older STM32 firmware forgets it at
a power cycle).  Guide: docs/guides/held-position.md
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from read_registers import read_register  # noqa: E402
from glonass import host_proto as HP  # noqa: E402

POS_LAT_E7, POS_LON_E7, POS_HGT_CM, POS_SIGMA_CM, POS_STATE = 0x64, 0x65, 0x66, 0x67, 0x68
NO_VALUE = 0x80000000
SOURCES = {0: "none", 1: "learned by survey-in", 2: "written by you"}


def as_u32(value):
    return int(round(value)) & 0xFFFFFFFF


def set_position(port, lat_deg, lon_deg, height_m, sigma_m):
    """Latitude, longitude and height are staged first; writing the sigma commits all of them together."""
    for address, value in ((POS_LAT_E7, lat_deg * 1e7), (POS_LON_E7, lon_deg * 1e7), (POS_HGT_CM, height_m * 100)):
        port.write(HP.encode_reg_write(address, as_u32(value)))
        time.sleep(0.02)
    port.write(HP.encode_reg_write(POS_SIGMA_CM, as_u32(sigma_m * 100)))
    time.sleep(0.02)


def clear_position(port):
    port.write(HP.encode_reg_write(POS_STATE, 0))
    time.sleep(0.02)


def describe(port):
    state = read_register(port, POS_STATE)
    if state is None:
        return "no reply: check the port, and that nothing else has it open"
    lat, lon, hgt, sigma = (read_register(port, a) for a in (POS_LAT_E7, POS_LON_E7, POS_HGT_CM, POS_SIGMA_CM))
    source = SOURCES.get(state & 3, state & 3)
    if lat in (None, NO_VALUE):
        return f"no position held; source {source}"
    i32 = lambda v: v - (1 << 32) if v >> 31 else v  # noqa: E731
    return (f"{i32(lat) / 1e7:.6f}, {i32(lon) / 1e7:.6f}, height {i32(hgt) / 100:.1f} m, sigma {sigma / 100:.1f} m; "
            f"{source}; used for timing: {'yes' if state >> 2 & 1 else 'no'}"
            f"{'; REFUSED: the receiver fixes disagree with it' if state >> 3 & 1 else ''}")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--port", required=True, help="serial port of the receiver")
    ap.add_argument("--lat", type=float, help="latitude, degrees, north positive")
    ap.add_argument("--lon", type=float, help="longitude, degrees, east positive")
    ap.add_argument("--height", type=float, help="ellipsoidal height, metres")
    ap.add_argument("--sigma", type=float, help="1-sigma uncertainty, metres")
    ap.add_argument("--clear", action="store_true", help="forget the held position; a survey starts with the next fix")
    args = ap.parse_args(argv)
    given = [v is not None for v in (args.lat, args.lon, args.height, args.sigma)]
    if any(given) and not all(given):
        ap.error("--lat, --lon, --height and --sigma go together")
    if args.sigma is not None and args.sigma <= 0:
        ap.error("--sigma must be above zero: zero is ignored by the receiver")
    import serial  # pyserial

    with serial.Serial(args.port, 115200, timeout=0.05) as port:
        if args.clear:
            clear_position(port)
        elif all(given):
            set_position(port, args.lat, args.lon, args.height, args.sigma)
        print(describe(port))
    return 0


if __name__ == "__main__":
    sys.exit(main())
