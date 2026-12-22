"""Receiver logger for a Raspberry Pi: holds the port, logs every line, polls key registers once a minute.

Pause (release the port, e.g. for carrier_update.py): touch ~/glonassl1/PAUSE ; resume: rm it.
Height aiding before the first 3D fix (register 0x59 ALT_HOLD_CM, firmware/gnss/fix.h): put the
ellipsoidal height in cm into ~/glonassl1/ALT_HOLD_CM; each poll writes it again when the receiver
reads back something else (boot value 0x80000000 = none, e.g. after a reboot).
Log: ~/glonassl1/logs/monitor_<UTC date>.log  (lines: '<UTC ISO> <text>'; 'REG ...' lines for polls)
"""
import os, sys, time, datetime as dt, serial
sys.path.insert(0, os.path.expanduser("~/glonassl1"))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from glonass import host_proto as HP
PORT = "/dev/ttyACM0"; HOME = os.path.expanduser("~/glonassl1"); PAUSE = os.path.join(HOME, "PAUSE")
REGS = [(0x07, "up"), (0x40, "mode"), (0x41, "trk"), (0x42, "fixes"), (0x43, "cpu"), (0x44, "health"), (0x4F, "boot"),
        (0x59, "alt_hold"), (0x5A, "fixes2d"), (0x5B, "codeloss"), (0x5F, "pps"), (0x62, "tunc"),  # pps: PPS_STATE
        (0x64, "pos_lat"), (0x65, "pos_lon"), (0x66, "pos_hgt"), (0x67, "pos_sigma"), (0x68, "pos"),  # held position
        (0x6A, "tsrc"), (0x6B, "tonly"),  # time source (firmware/gnss/proto.h TIME_SRC), time-only fed | refused << 16
        (0x6C, "drops"), (0x6D, "resrch"), (0x6E, "handback"), (0x6F, "bgcpu"), (0x70, "bgsrch"),  # search (0x6C-0x71)
        (0x71, "bglate"), (0x72, "fewr")]  # fewr: MAX2769B config frames sent, 8 per sequence
ALT_FILE = os.path.join(HOME, "ALT_HOLD_CM")
def alt_hold_cm():
    try:
        return int(open(ALT_FILE).read().split()[0]) & 0xFFFFFFFF
    except Exception:
        return None
def log_name():
    return os.path.join(HOME, "logs", "monitor_%s.log" % dt.datetime.now(dt.timezone.utc).strftime("%Y%m%d"))
def logf():
    return open(log_name(), "a", buffering=1)
def now(): return dt.datetime.now(dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%f")[:-3]


def poll(s, pending, f):
    """One register poll: log the answers to the previous one, re-apply the altitude hold if the receiver
    lost it, then ask again.  pending = {addr: value} collected since the last poll (emptied here)."""
    if pending: f.write(f"{now()} REG " + " ".join(f"{n}={pending.get(a, '?')}" for a, n in REGS) + "\n")
    want = alt_hold_cm()
    if want is not None and 0x59 in pending and pending[0x59] != want:
        s.write(HP.encode_reg_write(0x59, want)); time.sleep(0.02)
        f.write(f"{now()} MON alt_hold set {want - (1 << 32) if want >> 31 else want} cm\n")
    pending.clear()
    for a, _ in REGS: s.write(HP.encode_reg_read(a)); time.sleep(0.02)


def session(s, f, stop=lambda: os.path.exists(PAUSE)):
    """Log every NMEA line and poll the registers until stop(); returns the (possibly rolled-over) log file."""
    dec = HP.FrameDecoder(); buf = b""; next_poll = time.time() + 5; pending = {}
    first = True
    name = getattr(f, "name", None)
    while not stop():
        data = s.read(4096)
        if data:
            for fr in dec.feed(data):
                if fr.type == HP.TYPE_REG_READ_REPLY:
                    a, v = HP.parse_reg_read_reply(fr.payload); pending[a] = v
            buf += data
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                t = line.strip(b"\r").decode("ascii", "replace")
                if t.startswith("$"): f.write(f"{now()} {t}\n")
            if len(buf) > 8192: buf = buf[-1024:]
        if time.time() >= next_poll:
            poll(s, pending, f)
            next_poll = time.time() + (5 if first else 60)  # the first poll's answer is checked 5 s later
            first = False
        if name is not None and log_name() != name:  # UTC midnight: next day's file
            f.close(); f = logf(); name = f.name
    return f


def main():
    os.makedirs(os.path.join(HOME, "logs"), exist_ok=True)
    while True:
        if os.path.exists(PAUSE):
            time.sleep(2); continue
        try:
            s = serial.Serial(PORT, 115200, timeout=0.2)
        except Exception as e:
            with logf() as f: f.write(f"{now()} MON port open failed: {e}\n")
            time.sleep(5); continue
        f = logf(); f.write(f"{now()} MON port opened\n")
        try:
            f = session(s, f)
        except Exception as e:
            f.write(f"{now()} MON error: {e}\n")
        finally:
            try: s.close()
            except Exception: pass
            f.write(f"{now()} MON port released\n"); f.close()


if __name__ == "__main__":
    main()
