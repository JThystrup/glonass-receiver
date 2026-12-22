#!/usr/bin/env python3
"""Migen testbench of the carrier's FPGA <-> STM32 SPI link (gateware/litex/cores/mculink.py) against the reference
model glonass/mcu_link.py (docs/MCU_LINK.md).

The STM32 is an SPI-slave model built on glonass/mcu_link.Endpoint (the MCU side): on NSS falling it takes the
frame the model builds and shifts it out on MISO (mode 0: first bit at NSS falling, the next after every SCK
falling edge), samples MOSI on SCK rising edges, and hands the 64 bytes to the model on NSS rising.  A shadow
FPGA-side Endpoint receives the same MISO frames as the gateware, so the gateware's counters and flow-control
state are compared with the model's; every MOSI frame must decode with the model (magic, CRC, length), carry
sequence numbers +1, and its N / RXRDY must be what the model's rules give for the FIFO levels the gateware saw
when it started the frame.  The CPU side drives the UART-compatible CSRs (rxtx writes; the rx event's pending
bit pops a byte, as the LiteX UART's).

Scenarios (prints 'sim_mculink: PASS'):
  both_ways       PC <-> receiver traffic in both directions, delivered whole and in order; USB_UP seen
  mcu_full        the MCU's application stops taking bytes: its RXRDY drops, the FPGA holds back, nothing lost
  cpu_full        the CPU stops reading: the gateware's RXRDY drops (118-byte rule), the MCU holds back, no overrun
  bad_crc         one MISO frame corrupted: dropped whole, counted, the sequence gap counted
  no_mcu          nothing drives MISO (pull-up: 0xFF): bad magic per frame, the link goes down after link_timeout
                  frames and the FPGA sends without flow control (tx_nolink) -- the CPU never stalls
  timing          the real SCK = 12 MHz (4 sys clocks) and 20 us gap: NSS low for 512 bits + half a period, high
                  >= 20 us between frames, MOSI never changing at an SCK rising edge, idle frames every poll
                  interval; the defaults (12 MHz, 20 us, 1 ms)
  engine_both_ways  link v2: console and engine traffic in both directions at once, every stream delivered whole
                  and in order, the channels alternating, every frame's channel / ERXRDY the model's
  engine_flow     the CPU stops reading the engine channel: the gateware's ERXRDY drops, the MCU holds its engine
                  bytes back while the console keeps flowing, nothing lost or overrun
The other scenarios run the real SCK with a short gap and poll (the logic is the same, the simulation shorter).

Run with the LiteX venv: <litex-env>/Scripts/python.exe gateware/litex/sim_mculink.py [scenario ...]
"""

import importlib.util
import sys
import time
from collections import deque
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
sys.path.insert(0, str(HERE))

from migen import Record  # noqa: E402
from migen.sim import passive, run_simulation  # noqa: E402

from cores.mculink import MCULink  # noqa: E402

SYS_HZ = 48_000_000
FAST = {"sck_div": 4, "gap_us": 2, "poll_us": 50, "link_timeout": 4}
RX_DEPTH = 128  # MCULink's default
ERX_DEPTH = 256  # MCULink's default (engine channel)


def mcu_link_model():
    """glonass/mcu_link.py, loaded by path (stdlib only; the LiteX venv does not have the repo on its path)."""
    spec = importlib.util.spec_from_file_location("glonass_mcu_link", REPO / "glonass" / "mcu_link.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules["glonass_mcu_link"] = mod
    spec.loader.exec_module(mod)
    return mod


M = mcu_link_model()


def pads():
    return Record([("nss", 1), ("sck", 1), ("mosi", 1), ("miso", 1)])


class Bench:
    def __init__(self, params, mcu_present=True, mcu_capacity=4096, corrupt=None, miso_idle=1):
        self.pads = pads()
        self.dut = MCULink(self.pads, SYS_HZ, **params)
        M.LINK_TIMEOUT_FRAMES = params["link_timeout"]
        self.mcu = M.Endpoint(fpga=False, rx_capacity=mcu_capacity, usb_up=True)
        self.shadow = M.Endpoint(fpga=True, rx_capacity=RX_DEPTH, erx_capacity=ERX_DEPTH)  # the gateware, per the model
        self.mcu_present, self.corrupt, self.miso_idle = mcu_present, corrupt, miso_idle
        self.errors, self.frames, self.starts = [], [], []
        self.cpu_rx, self.mcu_rx = bytearray(), bytearray()
        self.cpu_erx, self.mcu_erx = bytearray(), bytearray()  # the engine channel's
        self.mcu_drain = self.cpu_drain = self.cpu_edrain = True
        self.cycle = 0
        self.edges = {"nss_fall": [], "nss_rise": [], "sck_rise": [], "mosi_at_rise": 0}

    # ---- the STM32 ----------------------------------------------------------------------------------
    @passive
    def slave(self):
        p = self.pads
        prev_nss, prev_sck, prev_mosi = 1, 0, 0
        out_bits, in_bits, i, nframe, miso_frame = [], [], 0, 0, b""
        yield p.miso.eq(self.miso_idle)
        while True:
            nss = (yield p.nss)
            sck, mosi = ((yield p.sck), (yield p.mosi)) if not (nss and prev_nss) else (0, 0)
            if prev_nss and not nss:
                self.edges["nss_fall"].append(self.cycle)
                if self.mcu_present:
                    miso_frame = self.mcu.next_frame()
                    if self.corrupt is not None:
                        miso_frame = self.corrupt(nframe, miso_frame)
                else:
                    miso_frame = M.missing_mcu_frame(self.miso_idle)
                out_bits = [(miso_frame[k // 8] >> (7 - k % 8)) & 1 for k in range(8 * M.FRAME_LEN)]
                in_bits, i = [], 0
                yield p.miso.eq(out_bits[0])
            elif not nss:
                if sck and not prev_sck:
                    in_bits.append(mosi)
                    self.edges["sck_rise"].append(self.cycle)
                    self.edges["mosi_at_rise"] += mosi != prev_mosi  # mode 0: MOSI stable at the rising edge
                if prev_sck and not sck:
                    i += 1
                    if i < len(out_bits):
                        yield p.miso.eq(out_bits[i])
            if nss and not prev_nss:
                self.edges["nss_rise"].append(self.cycle)
                rx_level, erx_level = (yield self.dut.rx_fifo.level), (yield self.dut.erx_fifo.level)
                self.end_of_frame(in_bits, miso_frame, nframe, rx_level, erx_level)
                nframe += 1
                yield p.miso.eq(self.miso_idle)
            prev_nss, prev_sck, prev_mosi = nss, sck, mosi
            if self.mcu_drain:
                self.mcu_rx += self.mcu.take()
                self.mcu_erx += self.mcu.take_engine()
            yield

    def end_of_frame(self, in_bits, miso_frame, nframe, rx_level, erx_level):
        if len(in_bits) != 8 * M.FRAME_LEN:
            self.errors.append(f"frame {nframe}: {len(in_bits)} SCK rising edges, expected {8 * M.FRAME_LEN}")
            return
        mosi = bytes(int("".join(map(str, in_bits[k:k + 8])), 2) for k in range(0, len(in_bits), 8))
        try:
            f = M.decode(mosi, M.MAGIC_FPGA)
        except M.FrameError as e:
            self.errors.append(f"frame {nframe}: the gateware sent a bad frame ({e})")
            return
        if f.seq != nframe & 0xFF:
            self.errors.append(f"frame {nframe}: sequence number {f.seq}")
        if len(self.starts) != nframe + 1:
            self.errors.append(f"frame {nframe}: {len(self.starts)} frame starts seen")
        else:
            want_n, want_rxrdy, _, want_e, want_erxrdy = self.starts[nframe]
            if (len(f.payload), f.rxrdy, f.engine, f.erxrdy) != (want_n, want_rxrdy, want_e, want_erxrdy):
                self.errors.append(f"frame {nframe}: N {len(f.payload)} RXRDY {int(f.rxrdy)} ENGINE {int(f.engine)} "
                                   f"ERXRDY {int(f.erxrdy)}; the model's rules give N {want_n} RXRDY {int(want_rxrdy)} "
                                   f"ENGINE {int(want_e)} ERXRDY {int(want_erxrdy)}")
        self.frames.append(f)
        if self.mcu_present:
            self.mcu.receive(mosi)
        # the model judges what the gateware received, with the gateware's RX FIFO occupancy as its buffer
        self.shadow.rx, self.shadow.erx = deque(bytes(rx_level)), deque(bytes(erx_level))
        self.shadow.receive(miso_frame)
        self.shadow.rx.clear()
        self.shadow.erx.clear()

    # ---- the frame-start decisions, judged by the model's rules --------------------------------------
    @passive
    def decisions(self):
        d = self.dut
        while True:
            if (yield d.start):
                level, rx_free = (yield d.tx_fifo.level), RX_DEPTH - (yield d.rx_fifo.level)
                elevel, erx_free = (yield d.etx_fifo.level), ERX_DEPTH - (yield d.erx_fifo.level)
                sh = self.shadow
                may, may_e = sh.may_send(), sh.may_send_engine()
                if (bool((yield d.may_send)), bool((yield d.may_send_e))) != (may, may_e):
                    self.errors.append(f"cycle {self.cycle}: gateware may_send {(yield d.may_send)} / "
                                       f"{(yield d.may_send_e)}, model {int(may)} / {int(may_e)}")
                # the model's channel choice (glonass/mcu_link.py Endpoint.next_frame)
                console, engine = level > 0 and may, elevel > 0 and may_e
                use_e = engine and (not console or not sh.last_engine)
                n = min(M.PAYLOAD_MAX, elevel if use_e else level) if (engine if use_e else console) else 0
                if n:
                    sh.last_engine = use_e
                self.starts.append((n, rx_free >= M.RXRDY_ROOM, level, bool(n and use_e), erx_free >= M.RXRDY_ROOM))
                if not self.shadow.link_up:
                    self.shadow.counters.tx_nolink += n
                self.shadow.counters.frames_tx += 1
            self.cycle += 1
            yield

    # ---- the CPU on the UART-compatible CSRs ---------------------------------------------------------
    def cpu_send(self, data: bytes):
        d = self.dut
        for b in data:
            while (yield d._txfull.status):
                yield
            yield d._rxtx.wr_data.eq(b)
            yield d._rxtx.wr_stb.eq(1)
            yield
            yield d._rxtx.wr_stb.eq(0)
            yield

    def cpu_send_engine(self, data: bytes):
        d = self.dut
        for b in data:
            while (yield d._eng_status.fields.txfull):
                yield
            yield d._eng_rxtx.wr_data.eq(b)
            yield d._eng_rxtx.wr_stb.eq(1)
            yield
            yield d._eng_rxtx.wr_stb.eq(0)
            yield

    @passive
    def cpu_reader(self):
        d = self.dut
        while True:
            if self.cpu_drain and not (yield d._rxempty.status):
                self.cpu_rx.append((yield d._rxtx.rd_data))
                yield d.ev.pending.wr_data.eq(0b10)  # the rx event's pending bit pops the byte (LiteX UART)
                yield d.ev.pending.wr_stb.eq(1)
                yield
                yield d.ev.pending.wr_stb.eq(0)
            if self.cpu_edrain and not (yield d._eng_status.fields.rxempty):
                self.cpu_erx.append((yield d._eng_rxtx.rd_data))
                yield d._eng_rxpop.wr_stb.eq(1)  # eng_rxpop: drop the byte just read
                yield
                yield d._eng_rxpop.wr_stb.eq(0)
            yield

    def counters(self):
        """The gateware's CSRs, after the last frame's judge / copy steps have run."""
        for _ in range(80):  # the copy of a full payload takes 59 clocks; the next frame is >= 1 gap away
            yield
        d = self.dut
        out = {}
        for name in ("frames_tx", "frames_rx", "bad_magic", "bad_crc", "seq_gaps", "tx_nolink", "rx_overrun"):
            out[name] = (yield getattr(d, "_" + name).status)
        # status is a CSRStatus with fields: the SoC's CSR bank assembles it from them, so read the fields here
        f = d._status.fields
        out.update(link_up=(yield f.link_up), peer_rxrdy=(yield f.peer_rxrdy), peer_usb_up=(yield f.peer_usb_up),
                   peer_erxrdy=(yield d._eng_status.fields.peer_erxrdy))
        return out

    def run(self, main):
        run_simulation(self.dut, [main(), self.slave(), self.decisions(), self.cpu_reader()])
        return self

    def compare_with_model(self, got: dict, tag: str):
        s, sh = self.shadow.counters, self.shadow
        want = {"frames_tx": s.frames_tx, "frames_rx": s.frames_rx, "bad_magic": s.bad_magic, "bad_crc": s.bad_crc,
                "seq_gaps": s.seq_gaps, "tx_nolink": s.tx_nolink, "rx_overrun": s.rx_overrun,
                "link_up": int(sh.link_up), "peer_rxrdy": int(sh.peer_rxrdy), "peer_usb_up": int(sh.peer_usb_up),
                "peer_erxrdy": int(sh.peer_erxrdy)}
        for k, v in want.items():
            if got[k] != v:
                self.errors.append(f"{tag}: {k} = {got[k]}, the model says {v}")


def frames(b: Bench, n: int, limit: int = 400_000):
    target = len(b.edges["nss_rise"]) + n
    for _ in range(limit):
        if len(b.edges["nss_rise"]) >= target:
            return
        yield
    b.errors.append(f"timeout waiting for {n} frames")


def until(b: Bench, cond, limit: int = 600_000):
    for _ in range(limit):
        if cond():
            return
        yield
    b.errors.append("timeout")


# ------------------------------------------------------------------------------------------- scenarios
def both_ways():
    b = Bench(FAST)
    up = bytes((i * 37 + 11) & 0xFF for i in range(300))  # receiver -> PC
    down = bytes((i * 91 + 5) & 0xFF for i in range(200))  # PC -> receiver
    b.mcu.send(down)
    res = {}

    def main():
        yield from b.cpu_send(up)
        yield from until(b, lambda: len(b.cpu_rx) >= len(down) and len(b.mcu_rx) >= len(up))
        yield from frames(b, 1)
        res.update((yield from b.counters()))

    b.run(main)
    if bytes(b.mcu_rx) != up:
        b.errors.append(f"MCU received {len(b.mcu_rx)} B, not the {len(up)} B sent, in order")
    if bytes(b.cpu_rx) != down:
        b.errors.append(f"CPU received {len(b.cpu_rx)} B, not the {len(down)} B sent, in order")
    if not res.get("peer_usb_up"):
        b.errors.append("USB_UP not seen")
    b.compare_with_model(res, "both_ways")
    return b, res


def mcu_full():
    b = Bench(FAST, mcu_capacity=200)  # RXRDY needs 118 free: the MCU says 0 once 83 bytes wait
    b.mcu_drain = False
    data = bytes(range(250))
    res = {}

    def main():
        yield from b.cpu_send(data[:120])
        yield from frames(b, 8)
        if b.mcu.counters.rx_overrun or len(b.mcu.rx) > b.mcu.rx_capacity:
            b.errors.append(f"MCU overrun: {len(b.mcu.rx)} B queued, {b.mcu.counters.rx_overrun} dropped")
        b.mcu_drain = True
        yield from b.cpu_send(data[120:])
        yield from until(b, lambda: len(b.mcu_rx) >= len(data))
        yield from frames(b, 1)
        res.update((yield from b.counters()))

    b.run(main)
    if bytes(b.mcu_rx) != data:
        b.errors.append(f"MCU received {len(b.mcu_rx)} B of {len(data)}, or out of order")
    if not any(s[2] and s[0] == 0 for s in b.starts[2:]):  # bytes waiting, none sent
        b.errors.append("the FPGA never held bytes back while the MCU's RXRDY was 0")
    b.compare_with_model(res, "mcu_full")
    return b, res


def cpu_full():
    b = Bench(FAST)
    b.cpu_drain = False  # the CPU reads nothing: the gateware's RXRDY must drop below 118 free bytes
    data = bytes((i * 7) & 0xFF for i in range(400))
    b.mcu.send(data)
    res = {}

    def main():
        yield from frames(b, 10)
        if not b.mcu.tx:
            b.errors.append("the MCU never held back")
        if not any(not s[1] for s in b.starts):
            b.errors.append("the gateware never cleared RXRDY")
        b.cpu_drain = True
        yield from until(b, lambda: len(b.cpu_rx) >= len(data))
        yield from frames(b, 1)
        res.update((yield from b.counters()))

    b.run(main)
    if bytes(b.cpu_rx) != data:
        b.errors.append(f"CPU received {len(b.cpu_rx)} B of {len(data)}, or out of order")
    if res.get("rx_overrun"):
        b.errors.append(f"gateware RX overrun {res['rx_overrun']}")
    b.compare_with_model(res, "cpu_full")
    return b, res


def bad_crc():
    def corrupt(n, raw):
        if n != 3:
            return raw
        raw = bytearray(raw)
        raw[20] ^= 0x01  # one payload bit: the CRC no longer matches
        return bytes(raw)

    b = Bench(FAST, corrupt=corrupt)
    b.mcu.send(bytes(range(200)))
    res = {}

    def main():
        yield from frames(b, 8)
        res.update((yield from b.counters()))

    b.run(main)
    if (res.get("bad_crc"), res.get("seq_gaps")) != (1, 1):
        b.errors.append(f"bad_crc {res.get('bad_crc')}, seq_gaps {res.get('seq_gaps')} (expected 1 / 1)")
    lost = 200 - len(b.cpu_rx) - len(b.mcu.tx)
    if lost != M.PAYLOAD_MAX:
        b.errors.append(f"{lost} bytes lost, expected exactly the corrupted frame's {M.PAYLOAD_MAX}")
    b.compare_with_model(res, "bad_crc")
    return b, res


def no_mcu():
    b = Bench(FAST, mcu_present=False)
    banner = b"LiteX BIOS banner over a link with no MCU " * 6
    res = {}

    def main():
        yield from b.cpu_send(banner)  # must not stall for good
        yield from until(b, lambda: sum(len(f.payload) for f in b.frames) >= len(banner))
        yield from frames(b, 1)
        res.update((yield from b.counters()))

    b.run(main)
    if b"".join(f.payload for f in b.frames) != banner:
        b.errors.append("the banner did not go out on MOSI whole and in order")
    if any(f.payload for f in b.frames[:FAST["link_timeout"]]):
        b.errors.append("payload sent before the link went down")
    if (res.get("tx_nolink"), res.get("link_up"), res.get("bad_magic")) != (len(banner), 0, len(b.frames)):
        b.errors.append(f"tx_nolink {res.get('tx_nolink')}, link_up {res.get('link_up')}, bad_magic {res.get('bad_magic')}")
    b.compare_with_model(res, "no_mcu")
    return b, res


def timing():
    b = Bench({"sck_div": 4, "gap_us": 20, "poll_us": 80, "link_timeout": 16})
    res = {}

    def main():
        yield from frames(b, 3)
        res.update((yield from b.counters()))

    b.run(main)
    e = b.edges
    per = {y - x for x, y in zip(e["sck_rise"], e["sck_rise"][1:]) if y - x < 50}
    if per != {4}:
        b.errors.append(f"SCK periods {sorted(per)} sys clocks, expected 4 (12 MHz)")
    lows = [r - f for f, r in zip(e["nss_fall"], e["nss_rise"])]
    if set(lows) != {512 * 4 + 2}:  # 512 bits and half a period of tail
        b.errors.append(f"NSS low for {lows} clocks, expected {512 * 4 + 2}")
    gaps = [f - r for r, f in zip(e["nss_rise"], e["nss_fall"][1:])]
    if not gaps or min(gaps) < 20 * 48:
        b.errors.append(f"NSS high between frames {gaps} clocks, at least 960 (20 us)")
    starts = {y - x for x, y in zip(e["nss_fall"], e["nss_fall"][1:])}
    if starts != {80 * 48}:
        b.errors.append(f"idle frame interval {sorted(starts)} clocks, expected {80 * 48}")
    if e["mosi_at_rise"]:
        b.errors.append(f"MOSI changed at {e['mosi_at_rise']} SCK rising edges")
    d = MCULink(pads(), SYS_HZ)
    if (d.sck_hz, d.gap_cycles, d.poll_cycles) != (12_000_000, 960, 48_000):
        b.errors.append(f"defaults: SCK {d.sck_hz} Hz, gap {d.gap_cycles}, poll {d.poll_cycles} clocks")
    b.compare_with_model(res, "timing")
    return b, res


def engine_both_ways():
    b = Bench(FAST)
    up, down = bytes((i * 37 + 11) & 0xFF for i in range(300)), bytes((i * 91 + 5) & 0xFF for i in range(200))
    eup = bytes((i * 13 + 7) & 0xFF for i in range(400))   # receiver -> engine (measurements)
    edown = bytes((i * 29 + 3) & 0xFF for i in range(250))  # engine -> receiver (results)
    b.mcu.send(down)
    b.mcu.send_engine(edown)
    res = {}

    def main():
        yield from b.cpu_send(up)
        yield from b.cpu_send_engine(eup)
        yield from until(b, lambda: len(b.cpu_rx) >= len(down) and len(b.mcu_rx) >= len(up)
                         and len(b.cpu_erx) >= len(edown) and len(b.mcu_erx) >= len(eup))
        yield from frames(b, 1)
        res.update((yield from b.counters()))

    b.run(main)
    for name, got, want in (("MCU console", b.mcu_rx, up), ("CPU console", b.cpu_rx, down),
                            ("MCU engine", b.mcu_erx, eup), ("CPU engine", b.cpu_erx, edown)):
        if bytes(got) != want:
            b.errors.append(f"{name}: {len(got)} B received, not the {len(want)} B sent in order")
    chans = [f.engine for f in b.frames if f.payload]
    if not any(x != y for x, y in zip(chans, chans[1:])) or not all(c in chans for c in (True, False)):
        b.errors.append(f"the MOSI channels never alternated: {chans}")
    b.compare_with_model(res, "engine_both_ways")
    return b, res


def engine_flow():
    b = Bench(FAST)
    b.cpu_edrain = False  # the receiver stops reading its engine FIFO: ERXRDY must drop (118-byte rule)
    edown = bytes((i * 5 + 1) & 0xFF for i in range(600))
    down = bytes((i * 3) & 0xFF for i in range(300))
    b.mcu.send_engine(edown)
    res = {}

    def main():
        yield from frames(b, 12)
        if not (len(b.mcu.etx) if hasattr(b.mcu, "etx") else b.mcu.etx_used):  # (the model / the C endpoint)
            b.errors.append("the MCU never held its engine bytes back")
        if not any(not s[4] for s in b.starts):
            b.errors.append("the gateware never cleared ERXRDY")
        b.mcu.send(down)  # the console keeps flowing meanwhile
        yield from until(b, lambda: len(b.cpu_rx) >= len(down))
        b.cpu_edrain = True
        yield from until(b, lambda: len(b.cpu_erx) >= len(edown))
        yield from frames(b, 1)
        res.update((yield from b.counters()))

    b.run(main)
    if bytes(b.cpu_erx) != edown or bytes(b.cpu_rx) != down:
        b.errors.append(f"engine {len(b.cpu_erx)} / {len(edown)} B, console {len(b.cpu_rx)} / {len(down)} B, or reordered")
    if res.get("rx_overrun"):
        b.errors.append(f"gateware RX overrun {res['rx_overrun']}")
    b.compare_with_model(res, "engine_flow")
    return b, res


def reset_request():
    """The MCU's reset frame (flag RESET, no payload, "BOOT" in bytes 4..7) pulses reset_req once, at its judge; the
    near misses do not: the magic one letter off (frame 3), the right magic as payload (N = 1, frame 5), the right
    frame with a bad CRC (frame 9).  The model's FPGA side counts the same (resets_seen)."""
    def craft(raw, magic: bytes, n: int, bad_crc: bool = False):
        body = bytearray(raw[:M.FRAME_LEN - 1])
        body[1] = n
        body[3] |= M.FLAG_RESET
        body[4:M.FRAME_LEN - 1] = bytes(M.FRAME_LEN - 5)
        body[4:8] = magic
        out = bytes(body) + bytes([M.crc8(bytes(body))])
        return out[:-1] + bytes([out[-1] ^ 1]) if bad_crc else out

    def corrupt(n, raw):
        if n == 3:
            return craft(raw, b"BOOX", 0)
        if n == 5:
            return craft(raw, M.RESET_MAGIC, 1)
        if n == 7:
            return craft(raw, M.RESET_MAGIC, 0)
        if n == 9:
            return craft(raw, M.RESET_MAGIC, 0, bad_crc=True)
        return raw

    b = Bench(FAST, corrupt=corrupt)
    pulses = []
    res = {}

    @passive
    def watch():
        while True:
            if (yield b.dut.reset_req):
                pulses.append((b.cycle, len(b.edges["nss_rise"])))
            yield

    def main():
        yield from frames(b, 12)
        res.update((yield from b.counters()))

    run_simulation(b.dut, [main(), b.slave(), b.decisions(), b.cpu_reader(), watch()])
    if [f for _, f in pulses] != [8]:  # one pulse, judged right after frame 7 (the 8th NSS rise)
        b.errors.append(f"reset_req pulses after frames {[f for _, f in pulses]}, expected one after frame 7")
    if b.shadow.resets_seen != 1:
        b.errors.append(f"the model saw {b.shadow.resets_seen} reset frames, expected 1")
    res["reset_pulses"] = len(pulses)
    b.compare_with_model(res, "reset_request")
    return b, res


SCENARIOS = (both_ways, mcu_full, cpu_full, bad_crc, no_mcu, timing, engine_both_ways, engine_flow, reset_request)


def main(argv=None) -> int:
    names = (argv if argv is not None else sys.argv[1:]) or [sc.__name__ for sc in SCENARIOS]
    unknown = set(names) - {sc.__name__ for sc in SCENARIOS}
    if unknown:
        print(f"sim_mculink: unknown scenario(s) {sorted(unknown)}; known: {[sc.__name__ for sc in SCENARIOS]}")
        return 2
    ok = True
    for sc in (sc for sc in SCENARIOS if sc.__name__ in names):
        t0 = time.perf_counter()
        b, res = sc()
        print(f"sim_mculink: {sc.__name__}: {len(b.frames)} frames, {b.cycle} clocks, {time.perf_counter() - t0:.0f} s; "
              + ", ".join(f"{k} {v}" for k, v in res.items()))
        for err in b.errors[:8]:
            print(f"  ERROR {err}")
        ok &= not b.errors
    print("sim_mculink: PASS" if ok else "sim_mculink: FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
