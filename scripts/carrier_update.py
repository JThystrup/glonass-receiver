#!/usr/bin/env python3
"""Update the carrier over its USB port: the receiver firmware rewrites its own flash (firmware/gnss/update.h).

    python scripts/carrier_update.py [--port auto] info
    python scripts/carrier_update.py [--port auto] backup [--out FILE]
    python scripts/carrier_update.py [--port auto] firmware <gnss.bin> [--dry-run] [--no-reboot] [--backup-dir DIR]
    python scripts/carrier_update.py [--port auto] restore <slot image> [--dry-run] [--no-reboot]
    python scripts/carrier_update.py [--port auto] recover <gnss.bin | slot image> [--trigger break|reboot|none]
    python scripts/carrier_update.py [--port auto] gateware --soc <soc dir> --fw <gnss.bin> --i-can-reach-j2 [--dry-run]

Needs a board whose SoC has the flash master and whose firmware has the update service: the live SDRAM SoC built by
soc.py --main-ram sdram (--flash-master is its default) and firmware/gnss built against it.  Other firmware does not
answer (``info`` says so and nothing is written).  Runs on Windows or Linux (the Raspberry Pi the board hangs off)
with pyserial only.  Nothing else may have the port open meanwhile: stop the logger (scripts/pi_monitor.py) first
(on Linux the tool checks /proc and refuses).

firmware   Write a new receiver firmware into the slot the BIOS boots, then reboot into it:
             1. the board answers as the carrier's receiver and its update service answers INFO;
             2. gnss.bin.soc (the build's sidecar) names the SoC the board runs (BUILD_ID, register 0x1C = CRC-32 of
                the SoC identifier): a firmware for another SoC build would not start (main_litex.c), so it is
                refused; it must be an SDRAM build (xip=0) and live (harness=0);
             3. the slot's current image is read back, checked against its own CRC and kept (--backup-dir, default
                ./ota_backups, with a .json naming the board's BUILD_ID) -- 'restore' puts it back;
             4. the new image is written into the staging area and proved there with the receiver's CRC; then the
                receiver copies it into the slot by itself (the slot is invalid for about a second, whatever the USB
                link does), proves the copy, and on CLOSE checks the slot the way the BIOS will;
             5. REBOOT (register 0x1F): the BIOS copies the slot into the SDRAM and starts it; the tool waits for it to
                answer with the same BUILD_ID, a fresh uptime and the new image's CRC as the image it booted, and
                watches it run for STABLE_S seconds with NMEA.
           If the copy fails, it is retried (staging still holds the image), then the backup goes back the same way.
           The receiver refuses REBOOT and the CHIPEN cycle while its slot is open or not proved valid (update.h
           "reset interlock"), so a half-written slot is never booted by anything this tool or the receiver does.
restore    The same with a slot image file (<u32 len><u32 crc32><firmware>, as 'backup' writes it); its .json, if
           there, must name the board's BUILD_ID.
backup     Read the slot's image (checked against its own CRC) into a file.
recover    When no firmware answers: get the BIOS to its console (--trigger break: a USB break, the STM32 sends the
           link's reset frame and the FPGA's CPU restarts -- needs a SoC and an STM32 firmware with the reset request,
           docs/MCU_LINK.md; reboot: the REBOOT register; none: wait for someone to power-cycle the board), load
           the given firmware into the SDRAM with the console's serialboot, prove it with the console's crc, start it
           with boot -- and then write it into the slot as 'firmware' does.
gateware   New bitstream + BIOS + firmware for a new SoC build, after carrier_load.py's own checks of the build (clock
           rule, timing, board, flash map) and a match of its flash map with the board's: all are staged and proved
           first, then the receiver copies the bitstream and BIOS, then the firmware, by itself.  The board runs them
           from its next power-up; until then it refuses every CPU reset it controls.  A power cut during the copy, or
           a bitstream that does not work, leaves a board only the JTAG header J2 brings back: --i-can-reach-j2.
info       ID, BUILD_ID, uptime, the update service's INFO and STATUS.

--dry-run reads and checks everything (backup included) and writes nothing.
"""

from __future__ import annotations

import argparse
import datetime as dt
import json
import os
import struct
import sys
import time
import zlib
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

from glonass import flash_update as U  # noqa: E402

ID_PREFIX = "GLONASS-L1 carrier fw v"
REG_UPTIME_S = 0x07
REG_BUILD_ID = 0x1C
REG_REBOOT, REBOOT_MAGIC = 0x1F, 0x5245424F
REBOOT_WAIT_S = 90.0
REBOOT_SETTLE_S = 3.0
STABLE_S = 20.0
NMEA_WAIT_S = 15.0
COPY_TRIES = 3
MAIN_RAM_BASE = 0x40000000  # where the carrier BIOS's flash boot copies the slot and jumps (memmap.MAIN_RAM_BASE)


class Refused(SystemExit):
    pass


def build_id_of(identifier: str) -> int:
    """REG_BUILD_ID of a SoC identifier (hal_litex.c crc32_str: zlib's CRC-32 of the string)."""
    return zlib.crc32(identifier.encode("ascii", "replace")) & 0xFFFF_FFFF


def sidecar(fw: Path) -> dict:
    """key=value lines of <fw>.soc (firmware/gnss/Makefile: identifier, build_dir, xip, app, harness, engine)."""
    out: dict = {}
    side = Path(str(fw) + ".soc")
    if side.exists():
        for line in side.read_text(encoding="utf-8", errors="replace").splitlines():
            if "=" in line:
                k, v = line.split("=", 1)
                out[k.strip()] = v.strip()
    return out


def slot_image(fw: bytes, slot_size: int) -> bytes:
    """The flash-boot image of a firmware (gateware/litex/memmap.py flash_image; the BIOS checks it)."""
    if not 32 <= len(fw) <= slot_size - 8:
        raise ValueError(f"a firmware of {len(fw)} B does not fit the {slot_size} B slot")
    return struct.pack("<II", len(fw), zlib.crc32(fw) & 0xFFFF_FFFF) + fw


def check_slot_image(img: bytes, slot_size: int) -> str | None:
    """Why ``img`` is not a slot image (None = it is one)."""
    if len(img) < 40:
        return "shorter than a header and a firmware"
    n, crc = struct.unpack_from("<II", img)
    if n != len(img) - 8 or not 32 <= n <= slot_size - 8:
        return f"its header says {n} B, the file holds {len(img) - 8}"
    if zlib.crc32(img[8:]) & 0xFFFF_FFFF != crc:
        return "its CRC does not match its header"
    return None


def firmware_problems(fw: Path, side: dict, board_build_id: int) -> list[str]:
    probs = []
    if not side:
        return [f"{fw}.soc is missing: the build's sidecar says which SoC the firmware was linked against"]
    ident = side.get("identifier")
    if not ident:
        probs.append(f"{fw}.soc names no SoC identifier")
    elif build_id_of(ident) != board_build_id:
        probs.append(f"{fw} was built for the SoC '{ident}' (BUILD_ID 0x{build_id_of(ident):08X}); the board's "
                     f"firmware reports BUILD_ID 0x{board_build_id:08X}: it would not start on this SoC (a new SoC "
                     f"needs 'gateware')")
    if side.get("xip") != "0":
        probs.append(f"{fw}.soc says xip={side.get('xip')}: the carrier's SDRAM SoC needs an SDRAM build (xip=0)")
    if side.get("harness", "0") != "0":
        probs.append(f"{fw}.soc says harness={side.get('harness')}: that is the scenario-player build, not the live "
                     f"receiver")
    return probs


def port_users(port: str) -> list[str]:
    """Other processes with ``port`` open (Linux /proc; elsewhere nothing is known)."""
    if not sys.platform.startswith("linux"):
        return []
    real = os.path.realpath(port)
    me = os.getpid()
    users = []
    for pid in filter(str.isdigit, os.listdir("/proc")):
        if int(pid) == me:
            continue
        try:
            for fd in os.listdir(f"/proc/{pid}/fd"):
                if os.path.realpath(f"/proc/{pid}/fd/{fd}") == real:
                    cmd = Path(f"/proc/{pid}/cmdline").read_bytes().replace(b"\0", b" ").decode(errors="replace")
                    users.append(f"{pid} {cmd.strip()}")
                    break
        except OSError:
            continue
    return users


class Session:
    def __init__(self, args) -> None:
        self.args = args
        port = args.port
        if port == "auto":
            port = U.find_port()
            if port is None:
                raise Refused("carrier_update: no 1209:0001 port (the carrier's STM32) -- give --port")
        others = port_users(port)
        if others and not args.allow_shared_port:
            raise Refused(f"carrier_update: {port} is open in another process -- stop it first (the logger?):\n  "
                          + "\n  ".join(others))
        self.port = port
        self.t = U.SerialTransport(port)
        self.c = U.Client(self.t, log=self.log)

    def log(self, s: str) -> None:
        print(s, flush=True)

    def identify(self) -> tuple[str, int, int]:
        ident = self.c.ident()
        if not ident.startswith(ID_PREFIX) or "GNSS" not in ident:
            raise Refused(f"carrier_update: the port answers '{ident}', not the carrier's receiver firmware")
        return ident, self.c.reg_read(REG_BUILD_ID), self.c.reg_read(REG_UPTIME_S)

    def service(self) -> U.Info:
        try:
            info = self.c.info()
        except U.NoService as e:
            raise Refused(f"carrier_update: {e}.  The board needs the SoC with the flash master and a firmware with "
                          f"the update service, installed once over J2 (docs/guides/updating-the-receiver.md)")
        if info.version != 1:
            raise Refused(f"carrier_update: update service version {info.version}; this tool speaks 1")
        if info.copying:
            raise Refused("carrier_update: the receiver is copying (an earlier session's COPY): wait for it, then "
                          "look at 'info'")
        return info


def progress_bar(label: str):
    last = [0.0]

    def show(stage, done, total) -> None:
        now = time.monotonic()
        if now - last[0] < 1.0 and done < total:
            return
        last[0] = now
        print(f"  {label} {stage}: {done}/{total} ({100.0 * done / max(total, 1):.0f} %)", flush=True)

    return show


# ------------------------------------------------------------------------------------------------ backups
def backup_paths(args, crc: int, build_id: int) -> tuple[Path, Path]:
    stamp = dt.datetime.now(dt.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    img = Path(args.backup_dir) / f"fw_slot_{stamp}_{build_id:08x}_{crc:08x}.img"
    return img, img.with_suffix(".json")


def save_backup(s: Session, img: bytes, build_id: int, ident: str, out: Path | None = None) -> Path:
    crc = struct.unpack_from("<I", img, 4)[0]
    path, meta = backup_paths(s.args, crc, build_id)
    if out is not None:
        path, meta = out, out.with_suffix(out.suffix + ".json")
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(img)
    meta.write_text(json.dumps({"build_id": f"0x{build_id:08X}", "crc": f"0x{crc:08X}", "length": len(img) - 8,
                                "id": ident, "port": s.port,
                                "time": dt.datetime.now(dt.timezone.utc).isoformat(timespec="seconds")}, indent=1),
                    encoding="utf-8")
    s.log(f"backup of the current slot: {path} ({len(img)} B, CRC 0x{crc:08X}, BUILD_ID 0x{build_id:08X})")
    return path


def backup_build_id(path: Path) -> int | None:
    for meta in (path.with_suffix(".json"), Path(str(path) + ".json")):
        if meta.exists():
            try:
                return int(json.loads(meta.read_text(encoding="utf-8"))["build_id"], 16)
            except (ValueError, KeyError, TypeError):
                return None
    return None


def read_slot(s: Session, info: U.Info) -> bytes | None:
    off, size = info.regions[U.REGION_FIRMWARE]
    s.log("reading the slot back ...")
    bar = progress_bar("backup")
    img = s.c.slot_image(off, size, lambda d, n: bar("read", d, n))
    if img is None:
        s.log("the slot holds no valid image (nothing to keep)")
    return img


# ------------------------------------------------------------------------------------------------ writing
def into_slot(s: Session, info: U.Info, image: bytes) -> None:
    """``image`` into staging (proved), then the receiver copies it into the slot (proved, retried); CLOSE must find
    the slot valid.  Raises on failure with the slot possibly invalid (the caller restores)."""
    c = s.c
    soff, ssize = info.regions[U.REGION_STAGING]
    foff, fsize = info.regions[U.REGION_FIRMWARE]
    if len(image) > min(ssize, fsize):
        raise Refused(f"carrier_update: {len(image)} B do not fit staging ({ssize} B) / the slot ({fsize} B)")
    c.open(U.REGION_STAGING)
    c.program(soff, image, progress_bar("staging"))
    c.open(U.REGION_FIRMWARE)
    for attempt in range(1, COPY_TRIES + 1):
        try:
            c.copy(soff, foff, len(image), progress_bar("copy"))
            c.verify(foff, image)
            break
        except U.BiosSeen:
            raise
        except U.UpdateError as e:
            s.log(f"copy into the slot, try {attempt}: {e}")
            if attempt == COPY_TRIES:
                raise
    dirty, slot = c.close()
    if slot != 1 or dirty & U.UD_FIRMWARE:
        raise U.UpdateError(f"after the copy the receiver finds the slot {'invalid' if slot == 0 else 'unchecked'}",
                            U.ST_VERIFY)


def stranded(s: Session, backup: Path | None, what: str) -> None:
    s.log("")
    s.log("!!! " + what)
    s.log("!!! The slot does NOT hold a valid image.  The receiver keeps running from its SDRAM and refuses every")
    s.log("!!! reset it controls (REBOOT, the CHIPEN cycle) until the slot is valid again.  Do NOT power-cycle it.")
    if backup is not None:
        s.log(f"!!! While it answers:   carrier_update.py restore {backup}")
        s.log(f"!!! If it was reset:    carrier_update.py recover {backup}")
    else:
        s.log("!!! While it answers:   carrier_update.py firmware <a gnss.bin for this SoC>")
        s.log("!!! If it was reset:    carrier_update.py recover <that gnss.bin>")


def install(s: Session, image: bytes, label: str, ident: str, build_id: int) -> int:
    args = s.args
    info = s.service()
    foff, fsize = info.regions[U.REGION_FIRMWARE]
    if len(image) > fsize:
        raise Refused(f"carrier_update: the image is {len(image)} B, the slot {fsize} B")
    want = U.crc32(image)
    if s.c.crc(foff, len(image)) == want and not args.force and not info.flags & U.UF_DIRTY_FW:
        s.log(f"the slot already holds this {label} (CRC 0x{want:08X}): nothing to write")
        return 0
    old = read_slot(s, info)
    backup = save_backup(s, old, build_id, ident) if old is not None else None
    if args.dry_run:
        s.log(f"dry run: would stage {len(image)} B (CRC 0x{want:08X}) at 0x{info.regions[U.REGION_STAGING][0]:06X}, "
              f"have the receiver copy it into the slot at 0x{foff:06X} and {'not ' if args.no_reboot else ''}reboot")
        return 0
    t0 = time.monotonic()
    try:
        into_slot(s, info, image)
    except U.BiosSeen:
        stranded(s, backup, "the FPGA's CPU was reset during the update (BIOS text on the port)")
        return 2
    except BaseException as e:  # also Ctrl-C: the slot must not be left as it is without a word
        s.log(f"carrier_update: writing the slot failed: {e!r}")
        if old is not None:
            for attempt in range(1, COPY_TRIES + 1):
                try:
                    s.log(f"putting the backup back (try {attempt}) ...")
                    time.sleep(2.0 * (attempt - 1))
                    into_slot(s, info, old)
                    s.log("the backup is back in the slot (copied, CRC checked, found valid); the running firmware "
                          "was never touched")
                    break
                except U.BiosSeen:
                    stranded(s, backup, "the FPGA's CPU was reset while the backup went back")
                    return 2
                except Exception as e2:  # noqa: BLE001
                    s.log(f"  failed: {e2!r}")
            else:
                stranded(s, backup, "the update failed and so did putting the backup back")
                return 2
        else:
            stranded(s, None, "the update failed and there was no valid image to put back")
            return 2
        if not isinstance(e, Exception):
            raise
        return 1
    s.log(f"slot written: staged, copied by the receiver, CRC checked, found valid -- {len(image)} B in "
          f"{time.monotonic() - t0:.1f} s ({s.c.resends} resends)")
    if args.no_reboot:
        s.log("not rebooted (--no-reboot): the next reboot or power-up starts the new firmware")
        return 0
    return reboot_and_wait(s, build_id, image, backup)


def reboot_and_wait(s: Session, build_id: int, image: bytes, backup: Path | None) -> int:
    """REBOOT, then the new firmware must answer: the same BUILD_ID, a fresh uptime, and as the image the BIOS booted
    (INFO boot_len / boot_crc: the slot header it read at its start) the new one's length and CRC."""
    want_len, want_crc = struct.unpack_from("<II", image)
    info = s.service()
    if info.held:
        s.log(f"carrier_update: the receiver holds resets (flags 0x{info.flags:02X}): not rebooting")
        return 1
    s.log("REBOOT: the BIOS copies the slot into the SDRAM and starts it ...")
    end = time.monotonic() + REBOOT_WAIT_S
    sent, t_sent = 0, 0.0
    while time.monotonic() < end:
        if sent < 3 and (sent == 0 or time.monotonic() - t_sent > 10.0):
            s.c.reg_write(REG_REBOOT, REBOOT_MAGIC)
            sent += 1
            t_sent = time.monotonic()
        time.sleep(REBOOT_SETTLE_S)
        try:
            ident, bid, up = s.identify()  # ID and register frames only: no 'Q' / ESC in them for a booting BIOS
        except (U.UpdateError, Refused):
            continue
        if up > time.monotonic() - t_sent + 5:  # still the old one: the REBOOT frame was lost (it has no reply)
            continue
        try:
            info = s.service()
        except (U.UpdateError, Refused):
            continue
        s.log(f"back: '{ident}', BUILD_ID 0x{bid:08X}, uptime {up} s, booted image CRC 0x{info.boot_crc:08X}")
        if bid != build_id:
            s.log("carrier_update: the BUILD_ID changed -- unexpected")
            return 1
        if (info.boot_len, info.boot_crc) != (want_len, want_crc):
            s.log(f"carrier_update: it booted an image of {info.boot_len} B with CRC 0x{info.boot_crc:08X}, not the new "
                  f"{want_len} B 0x{want_crc:08X}")
            return 1
        return watch(s, up)
    s.log(f"carrier_update: the receiver did not come back within {REBOOT_WAIT_S:.0f} s of the reboot.  The slot holds "
          f"the new firmware (proved valid before the reboot).  Next: carrier_update.py recover "
          f"{backup if backup else '<a gnss.bin for this SoC>'}")
    return 2


def watch(s: Session, up0: int) -> int:
    """The new firmware runs for STABLE_S without restarting, and sends NMEA."""
    t0 = time.monotonic()
    text = b""
    while time.monotonic() - t0 < STABLE_S or (b"$" not in text and time.monotonic() - t0 < NMEA_WAIT_S):
        try:
            text += s.c.drain(0.5)
        except U.BiosSeen:
            s.log("carrier_update: the new firmware restarted (BIOS text) within its first seconds")
            return 2
    try:
        _, _, up = s.identify()
    except (U.UpdateError, Refused):
        s.log("carrier_update: the new firmware stopped answering")
        return 2
    if up < up0:
        s.log(f"carrier_update: uptime {up} s after {time.monotonic() - t0:.0f} s: it restarted meanwhile")
        return 2
    s.log(f"running {time.monotonic() - t0:.0f} s, uptime {up} s; " +
          ("NMEA flowing" if b"$" in text else "no NMEA yet -- look at it"))
    return 0 if b"$" in text else 1


# ------------------------------------------------------------------------------------------------ commands
def cmd_info(s: Session) -> int:
    ident, bid, up = s.identify()
    print(f"ID        {ident}\nBUILD_ID  0x{bid:08X}\nuptime    {up} s")
    try:
        info = s.c.info()
    except U.NoService as e:
        print(f"service   none: {e}")
        return 1
    st = s.c.status()
    flags = [n for b, n in ((U.UF_BUSY, "busy"), (U.UF_OPEN, "open"), (U.UF_COPY, "copying"),
                            (U.UF_DIRTY_FW, "slot dirty"), (U.UF_DIRTY_GW, "gateware dirty"),
                            (U.UF_HELD, "resets held")) if info.flags & b]
    print(f"service   v{info.version}, JEDEC {info.jedec:06X}, flash {info.flash_size >> 10} KiB, chunk {info.chunk} B,"
          f" open {U.REGION_NAMES.get(info.open_region, '-')}, {', '.join(flags) or 'idle'}")
    for r, (off, size) in sorted(info.regions.items()):
        print(f"  {U.REGION_NAMES.get(r, r):9s} 0x{off:06X} + 0x{size:06X}")
    booted = f"{info.boot_len} B, CRC 0x{info.boot_crc:08X}" if info.boot_len is not None else "no valid header"
    print(f"booted    {booted}")
    print(f"status    last {U.STATUS_NAMES.get(st.last, st.last)}, pages written {st.writes}, blocks erased {st.erases}")
    return 0


def cmd_backup(s: Session) -> int:
    ident, bid, _ = s.identify()
    info = s.service()
    img = read_slot(s, info)
    if img is None:
        return 1
    save_backup(s, img, bid, ident, Path(s.args.out) if s.args.out else None)
    return 0


def cmd_firmware(s: Session) -> int:
    fw = Path(s.args.image)
    ident, bid, up = s.identify()
    s.log(f"board: '{ident}', BUILD_ID 0x{bid:08X}, uptime {up} s")
    probs = firmware_problems(fw, sidecar(fw), bid)
    if probs:
        raise Refused("carrier_update: refused:\n  " + "\n  ".join(probs))
    info = s.service()
    return install(s, slot_image(fw.read_bytes(), info.regions[U.REGION_FIRMWARE][1]), f"firmware {fw.name}", ident, bid)


def cmd_restore(s: Session) -> int:
    path = Path(s.args.image)
    img = path.read_bytes()
    ident, bid, up = s.identify()
    s.log(f"board: '{ident}', BUILD_ID 0x{bid:08X}, uptime {up} s")
    info = s.service()
    why = check_slot_image(img, info.regions[U.REGION_FIRMWARE][1])
    if why:
        raise Refused(f"carrier_update: {path} is not a slot image: {why}")
    owner = backup_build_id(path)
    if owner is not None and owner != bid and not s.args.force:
        raise Refused(f"carrier_update: {path} was taken from a board running BUILD_ID 0x{owner:08X}; this one runs "
                      f"0x{bid:08X}: it would not start here (--force to write it anyway)")
    return install(s, img, f"image {path.name}", ident, bid)


def cmd_recover(s: Session) -> int:
    args = s.args
    path = Path(args.image)
    raw = path.read_bytes()
    if check_slot_image(raw, 0x40000) is None:
        fw, side = raw[8:], {}
    else:
        fw, side = raw, sidecar(path)
        probs = [p for p in (firmware_problems(path, side, build_id_of(side.get("identifier", ""))) if side else
                             [f"{path}.soc is missing"]) if "would not start" not in p]
        if probs:
            raise Refused("carrier_update: refused:\n  " + "\n  ".join(probs))
    try:  # a firmware that still answers is better served by 'restore'; one that is copying must not be reset
        info = U.Client(s.t, timeout=0.3, retries=1).info()
    except U.UpdateError:
        info = None
    if info is not None:
        if info.copying:
            raise Refused("carrier_update: the receiver answers and is copying: wait for the copy, then 'info'")
        if not args.force:
            raise Refused("carrier_update: the receiver answers its update service: use 'restore' or 'firmware' "
                          "(--force to go through the BIOS anyway)")
    ldr = U.BiosLoader(s.t, s.log)
    if args.trigger == "break":
        s.log("break -> the STM32 sends the link's reset frame -> the FPGA's CPU restarts ...")
        s.t.send_break(0.25)
    elif args.trigger == "reboot":
        s.c.reg_write(REG_REBOOT, REBOOT_MAGIC)
    else:
        s.log(f"waiting up to {args.wait:.0f} s for the BIOS (power-cycle the board now) ...")
    if not ldr.stop_at_console(args.wait):
        hint = (" -- a board whose gateware predates the reset request ignores the break: power-cycle it and run "
                "with --trigger none" if args.trigger == "break" else "")
        raise Refused(f"carrier_update: no BIOS console within {args.wait:.0f} s{hint}")
    s.log(f"BIOS console: loading {len(fw)} B into the SDRAM at 0x{MAIN_RAM_BASE:08X} ...")
    ldr.serialboot_load(fw, MAIN_RAM_BASE, progress=progress_bar("serialboot"))
    got = ldr.ram_crc(MAIN_RAM_BASE, len(fw))
    if got != U.crc32(fw):
        raise Refused(f"carrier_update: the BIOS's CRC of the loaded image is 0x{got:08X}, not 0x{U.crc32(fw):08X}: "
                      f"not started (the board stays at the BIOS console; run recover again)")
    s.log(f"loaded image CRC 0x{got:08X} checked by the BIOS; starting it ...")
    ldr.boot(MAIN_RAM_BASE)
    s.c = U.Client(s.t, log=s.log)  # a fresh decoder after the console's text
    end = time.monotonic() + 30.0
    while True:
        try:
            ident, bid, up = s.identify()
            break
        except (U.UpdateError, Refused):
            if time.monotonic() > end:
                raise Refused("carrier_update: the loaded firmware does not answer (built for another SoC? it then "
                              "returns to the BIOS)")
    s.log(f"running from the SDRAM: '{ident}', BUILD_ID 0x{bid:08X}")
    if side.get("identifier") and build_id_of(side["identifier"]) != bid:
        raise Refused("carrier_update: it answers with another BUILD_ID than its sidecar names -- stopping")
    if args.no_write:
        s.log("not written into the slot (--no-write): the next reboot boots the slot again")
        return 0
    info = s.service()
    return install(s, slot_image(fw, info.regions[U.REGION_FIRMWARE][1]), f"recovered firmware {path.name}", ident, bid)


ECP5_PART = b"\xff\x00Part: LFE5U-25F"  # ecppack's comment header for the carrier's LFE5U-25F
ECP5_PREAMBLE = b"\xff\xff\xbd\xb3"
LFE5U_25_IDCODE = bytes.fromhex("41111043")  # VERIFY_ID's operand (the J-Link reads the same IDCODE over J2)


def bitstream_problem(bit: bytes) -> str | None:
    """Why ``bit`` is not an LFE5U-25 bitstream the carrier boots (None = it is one): the header only; the build's own
    checks are carrier_load.py's (gateware_problems)."""
    if not bit.startswith(ECP5_PART):
        return "not an ecppack bitstream for an LFE5U-25F"
    head = bit[:256]
    pre = head.find(ECP5_PREAMBLE)
    if pre < 0 or head.find(LFE5U_25_IDCODE, pre) < 0:
        return "no preamble / LFE5U-25 IDCODE check in its first 256 bytes"
    return None


def csr_constants(soc: Path) -> dict:
    out = {}
    for line in (soc / "csr.csv").read_text(encoding="utf-8").splitlines():
        f = line.split(",")
        if len(f) >= 3 and f[0] == "constant":
            out[f[1]] = f[2]
    return out


def gateware_problems(soc: Path, fw: Path) -> list[str]:
    """carrier_load.py's checks of a build it would write over J2 (board, clock rule, timing, freshness, flash map,
    firmware for this SoC) -- the same build may go in remotely only if they all pass."""
    import importlib.util

    path = HERE / "carrier_load.py"
    if not path.exists():
        return [f"{path} not found: its checks are required for 'gateware'"]
    spec = importlib.util.spec_from_file_location("carrier_load_for_update", path)
    cl = importlib.util.module_from_spec(spec)
    sys.modules["carrier_load_for_update"] = cl
    try:
        spec.loader.exec_module(cl)
    except Exception as e:  # noqa: BLE001
        return [f"carrier_load.py does not load here ({e!r}): its checks are required for 'gateware'"]
    probs = list(cl.bitstream_problems(soc / "gateware" / "glonass_soc.bit")) + list(cl.soc_problems(soc))
    _, fprobs = cl.firmware_image(fw, soc)
    return probs + list(fprobs)


def cmd_gateware(s: Session) -> int:
    args = s.args
    if not args.i_can_reach_j2:
        raise Refused("carrier_update: gateware rewrites the bitstream: a power cut during the copy or a bitstream "
                      "that does not work leaves a board only the JTAG header J2 brings back.  Add --i-can-reach-j2 "
                      "when someone can.")
    soc, fw = Path(args.soc), Path(args.fw)
    bit = (soc / "gateware" / "glonass_soc.bit").read_bytes()
    bios = (soc / "software" / "bios" / "bios.bin").read_bytes()
    k = csr_constants(soc)
    ident = k.get("config_identifier", "")
    probs = []
    why = bitstream_problem(bit)
    if why:
        probs.append(f"{soc}/gateware/glonass_soc.bit: {why}")
    for name in ("glonass_flash_master", "glonass_mcu_link_reset"):
        if k.get(name) != "1":
            probs.append(f"{soc} has no {name}: after it, the board could not be updated (or rescued) from afar")
    side = sidecar(fw)
    if side.get("identifier") != ident:
        probs.append(f"{fw} was built for '{side.get('identifier')}', not for {soc} ('{ident}')")
    probs += firmware_problems(fw, side, build_id_of(ident))
    probs += gateware_problems(soc, fw)
    if probs:
        raise Refused("carrier_update: refused:\n  " + "\n  ".join(probs))
    ident_now, bid, _ = s.identify()
    info = s.service()
    goff, gsize = info.regions[U.REGION_GATEWARE]
    soff, ssize = info.regions[U.REGION_STAGING]
    foff, fsize = info.regions[U.REGION_FIRMWARE]
    bios_off, bios_max = int(k["glonass_xip_bios_offset"]), int(k["glonass_xip_bios_max"])
    new_map = {"firmware": (int(k["glonass_xip_fw_offset"]), int(k["glonass_xip_fw_max"])),
               "staging": (int(k.get("glonass_scenario_flash_offset", "-1")),
                           int(k.get("glonass_scenario_flash_max", "-1")))}
    if new_map["firmware"] != (foff, fsize) or new_map["staging"] != (soff, ssize) or goff != 0 or \
            bios_off + bios_max != foff:
        raise Refused(f"carrier_update: the new build's flash map {new_map} (BIOS 0x{bios_off:06X}+0x{bios_max:X}) is "
                      f"not the board's (firmware 0x{foff:06X}+0x{fsize:X}, staging 0x{soff:06X}+0x{ssize:X})")
    if len(bit) > bios_off or len(bios) > bios_max:
        raise Refused(f"carrier_update: bitstream {len(bit)} B / BIOS {len(bios)} B do not fit 0x{bios_off:X} / "
                      f"0x{bios_max:X}")
    gate = bit + b"\xff" * (bios_off - len(bit)) + bios
    fw_img = slot_image(fw.read_bytes(), fsize)
    fw_stage = soff + -(-len(gate) // U.BLOCK) * U.BLOCK
    if fw_stage + len(fw_img) > soff + ssize:
        raise Refused(f"carrier_update: bitstream + BIOS + firmware ({len(gate)} + {len(fw_img)} B) do not fit staging")
    old = read_slot(s, info)
    if old is not None:
        save_backup(s, old, bid, ident_now)
    if args.dry_run:
        s.log(f"dry run: would stage {len(gate)} B of bitstream + BIOS at 0x{soff:06X} and the firmware at "
              f"0x{fw_stage:06X}, have the receiver copy them over 0x000000 and 0x{foff:06X}; the new gateware runs "
              f"from the next power-up")
        return 0
    c = s.c
    c.open(U.REGION_STAGING)
    c.program(soff, gate, progress_bar("staging gateware"))
    c.program(fw_stage, fw_img, progress_bar("staging firmware"))
    s.log("bitstream + BIOS + firmware staged, CRCs checked")
    for region, src, dst, img, what in ((U.REGION_GATEWARE, soff, goff, gate, "bitstream + BIOS"),
                                        (U.REGION_FIRMWARE, fw_stage, foff, fw_img, "firmware")):
        c.open(region)
        for attempt in range(1, COPY_TRIES + 1):
            try:
                s.log(f"the receiver copies the {what} (try {attempt}) ...")
                c.copy(src, dst, len(img), progress_bar("copy"))
                c.verify(dst, img)
                break
            except U.BiosSeen:
                s.log("!!! the FPGA's CPU was reset during the gateware copy.  Do NOT power-cycle: get to J2.")
                return 2
            except U.UpdateError as e:
                s.log(f"  failed: {e}")
                if attempt == COPY_TRIES:
                    s.log(f"!!! the {what} region is NOT valid.  The running SoC is fine until its next power-up: do "
                          f"NOT power-cycle it.  Run 'gateware' again (staging still holds the images), or get to J2.")
                    return 2
    dirty, slot = c.close()
    s.log(f"gateware and firmware in place, CRCs checked (slot {'valid' if slot == 1 else 'NOT valid'}).  The board "
          f"runs them from its next power-up; until then it refuses REBOOT and the CHIPEN cycle.  Power-cycle it now "
          f"(~/carrier/powercycle.py on the Pi), then: carrier_update.py info")
    return 0 if slot == 1 else 2


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("--port", default="auto", help="serial port of the carrier's STM32 (auto: VID:PID 1209:0001)")
    p.add_argument("--allow-shared-port", action="store_true", help="do not refuse a port another process has open")
    p.add_argument("--backup-dir", default="ota_backups", help="where the slot's old image is kept")
    p.add_argument("--dry-run", action="store_true", help="check and read everything, write nothing")
    p.add_argument("--no-reboot", action="store_true", help="write, but leave the running firmware running")
    p.add_argument("--force", action="store_true",
                   help="write even if the slot already holds the image; restore another board's backup; recover "
                        "through the BIOS although the firmware answers")
    sub = p.add_subparsers(dest="cmd", required=True)
    sub.add_parser("info")
    b = sub.add_parser("backup")
    b.add_argument("--out")
    f = sub.add_parser("firmware")
    f.add_argument("image", help="gnss.bin (with gnss.bin.soc next to it)")
    r = sub.add_parser("restore")
    r.add_argument("image", help="a slot image (<u32 len><u32 crc32><firmware>), e.g. a backup")
    rc = sub.add_parser("recover")
    rc.add_argument("image", help="gnss.bin (with its .soc) or a slot image (a backup)")
    rc.add_argument("--trigger", choices=("break", "reboot", "none"), default="break")
    rc.add_argument("--wait", type=float, default=None, help="seconds to wait for the BIOS (default 30; none: 180)")
    rc.add_argument("--no-write", action="store_true", help="start it from the SDRAM only, leave the slot alone")
    g = sub.add_parser("gateware")
    g.add_argument("--soc", required=True, help="the new carrier SoC build directory")
    g.add_argument("--fw", required=True, help="gnss.bin built against that SoC")
    g.add_argument("--i-can-reach-j2", action="store_true")
    args = p.parse_args(argv)
    if args.cmd == "recover" and args.wait is None:
        args.wait = 180.0 if args.trigger == "none" else 30.0
    s = Session(args)
    try:
        return {"info": cmd_info, "backup": cmd_backup, "firmware": cmd_firmware, "restore": cmd_restore,
                "gateware": cmd_gateware, "recover": cmd_recover}[args.cmd](s)
    except U.BiosSeen as e:
        print(f"carrier_update: {e}.  Stopped sending.  If the slot is valid the BIOS boots it; else: recover",
              file=sys.stderr)
        return 2
    except U.UpdateError as e:
        print(f"carrier_update: {e}", file=sys.stderr)
        return 1
    finally:
        s.t.close()


if __name__ == "__main__":
    sys.exit(main())
