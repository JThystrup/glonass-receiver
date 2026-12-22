"""Ask a running receiver how it is doing, over the binary protocol on the same serial port as the NMEA.

    python examples/read_registers.py --port COMx
    python examples/read_registers.py --port /dev/ttyACM0

Reading registers changes nothing on the receiver.  Only one program can hold the port: close any viewer first
(on a Pi running scripts/pi_monitor.py, touch ~/glonassl1/PAUSE, then remove it afterwards).
Every register: docs/firmware/registers.md
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from glonass import host_proto as HP  # noqa: E402

UPTIME_S, MODE, TRACKED, FIXES, CPU_PERMILLE, HEALTH = 0x07, 0x40, 0x41, 0x42, 0x43, 0x44
PPS_STATE, TIME_UNC_NS, FE_WRITES = 0x5F, 0x62, 0x72
MODES = {0: "boot", 1: "searching", 2: "tracking", 3: "stopped", 4: "fault"}
TIME_STATES = {0: "none", 1: "starting", 2: "valid", 3: "holdover", 4: "stream fault", 5: "expired"}


def read_register(port, address, timeout_s=1.5):
    """Send one read request and wait for its reply; NMEA text in between is ignored.  None if nothing answers."""
    decoder = HP.FrameDecoder()
    port.write(HP.encode_reg_read(address))
    end = time.monotonic() + timeout_s
    while time.monotonic() < end:
        for frame in decoder.feed(port.read(256)):
            if frame.type == HP.TYPE_REG_READ_REPLY:
                got, value = HP.parse_reg_read_reply(frame.payload)
                if got == address:
                    return value
    return None


def report(port):
    """A few lines of plain text from the registers that matter most."""
    regs = {a: read_register(port, a) for a in (UPTIME_S, MODE, TRACKED, FIXES, CPU_PERMILLE, HEALTH, PPS_STATE,
                                                TIME_UNC_NS, FE_WRITES)}
    if regs[UPTIME_S] is None:
        return "no reply: check the port, that nothing else has it open, and that the firmware is running"
    pps = regs[PPS_STATE] or 0
    uncertainty = regs[TIME_UNC_NS]
    return "\n".join([
        f"up {regs[UPTIME_S]} s, {MODES.get(regs[MODE], regs[MODE])}, {regs[TRACKED]} satellites tracked, "
        f"{regs[FIXES]} fixes, CPU {regs[CPU_PERMILLE] / 10:.1f} %",
        f"time {TIME_STATES.get(pps & 7, pps & 7)}, last solution {pps >> 8} s ago, "
        f"uncertainty {'-' if uncertainty == 0xFFFFFFFF else f'{uncertainty} ns'}, PPS output {'on' if pps >> 5 & 1 else 'off'}",
        f"health 0x{regs[HEALTH]:X} ({'clean' if not regs[HEALTH] else 'see docs/firmware/registers.md'}), "
        f"MAX2769B configuration sent {(regs[FE_WRITES] or 0) // 8} time(s)",
    ])


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--port", required=True, help="serial port of the receiver")
    args = ap.parse_args(argv)
    import serial  # pyserial

    # Set the baud and timeout once, at open: changing them on an open port has dropped bytes on another USB bridge.
    with serial.Serial(args.port, 115200, timeout=0.05) as port:
        print(report(port))
    return 0


if __name__ == "__main__":
    sys.exit(main())
