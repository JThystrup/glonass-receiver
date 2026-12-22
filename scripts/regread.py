"""Read the receiver's registers over the binary host protocol.

    python scripts/regread.py <port> [<address> ...]        # e.g. COMx 0x40 0x42; without addresses: the common ones

One line per register: address, name, value in hexadecimal and in decimal.  The port is opened once, at the
receiver's baud.  Run it from the repository root (on a Raspberry Pi: from the folder that holds glonass/).
"""
import sys
import time

import serial

sys.path.insert(0, ".")
from glonass import host_proto as HP  # noqa: E402

REGS = {0x00: "ID", 0x07: "UPTIME_S", 0x1C: "BUILD_ID", 0x1D: "BUILD_FLAGS", 0x40: "MODE", 0x41: "TRACKED",
        0x42: "FIXES", 0x43: "CPU_PERMILLE", 0x44: "HEALTH", 0x4F: "BOOT_FLAGS", 0x50: "ACQ_CAND",
        0x51: "SAMPLE_RATE_HZ", 0x46: "SAMPLE_LO", 0x4A: "ISR_MAX_US", 0x54: "LED", 0x55: "STREAM_TIMEOUTS",
        0x56: "STREAM_CDC_DROPS", 0x57: "STREAM_LIVE_DROPS", 0x58: "STREAM_FAULTS_BASE"}
TRIES = 3
REPLY_S = 1.5  # the firmware answers from its main loop: a search step or a fix may come first


def read(port, decoder, address):
    """One register's value, or None when nothing answers."""
    for _ in range(TRIES):
        port.write(HP.encode_reg_read(address))
        t0 = time.monotonic()
        while time.monotonic() - t0 < REPLY_S:
            for frame in decoder.feed(port.read(512)):
                if frame.type == HP.TYPE_REG_READ_REPLY:
                    a, value = HP.parse_reg_read_reply(frame.payload)
                    if a == address:
                        return value
    return None


def main(argv):
    if len(argv) < 2 or argv[1].startswith("-"):
        print(__doc__)
        return 2
    decoder = HP.FrameDecoder()
    with serial.Serial(argv[1], HP.RECEIVER_BAUD, timeout=0.05) as port:
        for address in [int(a, 0) for a in argv[2:]] or list(REGS):
            value = read(port, decoder, address)
            text = f"0x{value:08X}  {value}" if value is not None else "no reply"
            print(f"0x{address:02X} {REGS.get(address, '?'):15s} {text}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
