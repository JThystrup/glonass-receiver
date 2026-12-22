"""Print the receiver's position and satellites, line by line, from its NMEA stream.

    python examples/read_nmea.py --file examples/sample.nmea     (no hardware: a recorded stream)
    python examples/read_nmea.py --port COMx                     (Windows: the receiver's serial port)
    python examples/read_nmea.py --port /dev/ttyACM0             (Linux, Raspberry Pi)

Stop with Ctrl-C.  The serial settings are 115200 baud, 8N1.  Sentences: docs/firmware/nmea.md
"""
import argparse
import functools
import sys


def checksum_ok(sentence):
    """An NMEA sentence ends in *hh: the XOR of every character between $ and *."""
    body, star, given = sentence[1:].partition("*")
    return bool(star) and format(functools.reduce(lambda a, c: a ^ ord(c), body, 0), "02X") == given[:2].upper()


def degrees(value, hemisphere):
    """NMEA writes 4908.65 N for 49 degrees 8.65 minutes."""
    whole = int(float(value) / 100)
    deg = whole + (float(value) - whole * 100) / 60
    return -deg if hemisphere in ("S", "W") else deg


def describe_gga(f):
    """One line from a GGA sentence's fields.  Quality: 0 no fix, 1 a fix, 7 time only (a held position repeated)."""
    utc = f"{f[1][:2]}:{f[1][2:4]}:{f[1][4:6]}" if f[1] else "--:--:--"
    quality = f[6]
    if quality in ("", "0"):
        return f"{utc}  no fix"
    if quality == "7":
        return f"{utc}  time only, {int(f[7])} satellite(s)"
    return (f"{utc}  {degrees(f[2], f[3]):.5f}, {degrees(f[4], f[5]):.5f}  height {f[9]} m  "
            f"{int(f[7])} satellites  HDOP {f[8]}")


def describe_gsv(f):
    """Each satellite in a GSV sentence: GLONASS IDs are the slot number + 64, the last field of four is C/N0."""
    out = []
    for i in range(4, len(f) - 3, 4):
        if f[i] and f[i + 3]:
            out.append(f"slot {int(f[i]) - 64}: {f[i + 3]} dB-Hz")
    return "  " + ", ".join(out) if out else None


def describe(line):
    """A printable description of one line of the stream, or None for anything else."""
    line = line.strip()
    if not line.startswith("$") or not checksum_ok(line):
        return None  # start-up text, or a line that lost characters
    fields = line.split("*")[0].split(",")
    if fields[0].endswith("GGA"):
        return describe_gga(fields)
    if fields[0].endswith("GSV"):
        return describe_gsv(fields)
    return None


def lines_from(args):
    if args.file:
        with open(args.file, errors="replace") as fh:
            yield from fh
        return
    import serial  # pyserial

    with serial.Serial(args.port, 115200, timeout=1.0) as port:
        while True:
            yield port.readline().decode("ascii", "replace")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--port", help="serial port of the receiver")
    src.add_argument("--file", help="a recorded NMEA file")
    args = ap.parse_args(argv)
    try:
        for line in lines_from(args):
            text = describe(line)
            if text:
                print(text, flush=True)
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
