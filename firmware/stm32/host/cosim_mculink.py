#!/usr/bin/env python3
"""Co-simulation: the real link gateware (gateware/litex/cores/mculink.py) against the real STM32 link code
(firmware/stm32/src/link.c, host DLL from host/stm32_host.py).

gateware/litex/sim_mculink.py's testbench is used unchanged; only its STM32 slave model's frame logic (a
glonass/mcu_link.py Endpoint) is replaced by stm32_host.CEndpoint, so every MISO frame the gateware receives
was built by the firmware's link_build_frame() and every MOSI frame goes through link_take_frame().  The
testbench's own checks (the model-judged FPGA shadow, delivery whole and in order, the counters) all apply.

Scenarios: sim_mculink's (both_ways mcu_full cpu_full bad_crc no_mcu timing) and
  usb_closed   the MCU-only rule: no host has the CDC port open, so the C side keeps RXRDY = 1, reports
               USB_UP = 0 and drops the payload (counted) -- the FPGA never holds back; then the port opens and
               bytes are delivered
  quick        both_ways with less traffic (the default test tier; Migen runs ~8 s per frame)
With no scenario named, all of them run.

Run with the LiteX venv (migen):
    <litex-env>/Scripts/python.exe firmware/stm32/host/cosim_mculink.py --dll <stm32_link_host.dll> [scenario ...]
Prints 'cosim_mculink: PASS' when every scenario passes.
"""

from __future__ import annotations

import argparse
import importlib.util
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
SIM = REPO / "gateware" / "litex" / "sim_mculink.py"


def _load(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


H = _load("stm32_host_cosim", HERE / "stm32_host.py")
sim = _load("sim_mculink_cosim", SIM)
LIB = None


class CBench(sim.Bench):
    """sim_mculink.Bench with the STM32 side's frame logic in C."""

    def __init__(self, params, mcu_present=True, mcu_capacity=4096, corrupt=None, miso_idle=1):
        super().__init__(params, mcu_present=mcu_present, mcu_capacity=mcu_capacity, corrupt=corrupt,
                         miso_idle=miso_idle)
        self.mcu = H.CEndpoint(LIB, rx_capacity=mcu_capacity, usb_up=True)


def quick():
    """both_ways, shorter (the default test tier): 100 B receiver -> PC and 80 B PC -> receiver at once."""
    b = sim.Bench(sim.FAST)
    up = bytes((i * 37 + 11) & 0xFF for i in range(100))
    down = bytes((i * 91 + 5) & 0xFF for i in range(80))
    b.mcu.send(down)
    res = {}

    def main():
        yield from b.cpu_send(up)
        yield from sim.until(b, lambda: len(b.cpu_rx) >= len(down) and len(b.mcu_rx) >= len(up))
        yield from sim.frames(b, 1)
        res.update((yield from b.counters()))

    b.run(main)
    if bytes(b.mcu_rx) != up or bytes(b.cpu_rx) != down:
        b.errors.append(f"delivered {len(b.mcu_rx)} / {len(up)} B up, {len(b.cpu_rx)} / {len(down)} B down, "
                        "or out of order")
    c = b.mcu.counters
    if (c.frames_rx, c.bad_magic, c.bad_crc, c.seq_gaps, c.rx_overrun) != (len(b.frames), 0, 0, 0, 0):
        b.errors.append(f"C counters {c}")
    if not res.get("peer_usb_up"):
        b.errors.append("USB_UP not seen")
    b.compare_with_model(res, "quick")
    return b, res


def usb_closed():
    b = sim.Bench(sim.FAST)
    b.mcu.usb_up = False
    b.mcu_drain = False  # nobody reads: with the port closed the C side must drop, never hold the FPGA back
    first = bytes((i * 13 + 7) & 0xFF for i in range(400))
    second = bytes((i * 29 + 3) & 0xFF for i in range(150))
    res, mid = {}, {}

    def main():
        yield from b.cpu_send(first)
        yield from sim.until(b, lambda: sum(len(f.payload) for f in b.frames) >= len(first))
        yield from sim.frames(b, 1)
        mid.update((yield from b.counters()))
        mid["c"] = b.mcu.counters
        mid["queued"] = len(b.mcu.rx)
        b.mcu.usb_up = True  # a host opens the port
        b.mcu_drain = True
        yield from sim.frames(b, 2)
        yield from b.cpu_send(second)
        yield from sim.until(b, lambda: len(b.mcu_rx) >= len(second))
        yield from sim.frames(b, 1)
        res.update((yield from b.counters()))

    b.run(main)
    c = mid.get("c")
    if c is None or c.rx_dropped_closed != len(first) or mid.get("queued"):
        b.errors.append(f"port closed: {getattr(c, 'rx_dropped_closed', None)} B dropped (expected {len(first)}), "
                        f"{mid.get('queued')} B queued (expected 0)")
    if mid.get("peer_usb_up") != 0 or mid.get("peer_rxrdy") != 1:
        b.errors.append(f"port closed: the gateware saw USB_UP {mid.get('peer_usb_up')} RXRDY {mid.get('peer_rxrdy')}"
                        " (expected 0 / 1)")
    if any(s[2] and s[0] == 0 for s in b.starts[1:len(b.starts) // 2]):  # (n, rxrdy, level, ...): bytes held back
        b.errors.append("the FPGA held bytes back while the port was closed")
    if bytes(b.mcu_rx) != second:
        b.errors.append(f"after the port opened: {len(b.mcu_rx)} B received, not the {len(second)} B sent, in order")
    if not res.get("peer_usb_up") or res.get("rx_overrun") or res.get("tx_nolink"):
        b.errors.append(f"after the port opened: {res}")
    b.compare_with_model(res, "usb_closed")
    return b, res


SCENARIOS = {sc.__name__: sc for sc in sim.SCENARIOS}
SCENARIOS["usb_closed"] = usb_closed
SCENARIOS["quick"] = quick


def main(argv=None) -> int:
    global LIB
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--dll", type=Path, help="stm32_link_host.dll (default: build it with stm32_host.build_dll)")
    ap.add_argument("scenarios", nargs="*")
    a = ap.parse_args(argv)
    names = a.scenarios or list(SCENARIOS)
    unknown = set(names) - set(SCENARIOS)
    if unknown:
        print(f"cosim_mculink: unknown scenario(s) {sorted(unknown)}; known: {list(SCENARIOS)}")
        return 2
    dll = a.dll or H.build_dll()
    LIB = H.load(dll)
    sim.Bench = CBench  # the scenario functions construct sim.Bench by its module-level name
    print(f"cosim_mculink: STM32 side = {dll} (firmware/stm32/src/link.c)")
    ok = True
    for name in names:
        t0 = time.perf_counter()
        b, res = SCENARIOS[name]()
        if not isinstance(b.mcu, H.CEndpoint):
            b.errors.append("the MCU endpoint is not the C one")
        c = b.mcu.counters
        print(f"cosim_mculink: {name}: {len(b.frames)} frames, {b.cycle} clocks, {time.perf_counter() - t0:.0f} s; "
              + ", ".join(f"{k} {v}" for k, v in res.items())
              + f" | C: frames_rx {c.frames_rx} frames_tx {c.frames_tx} bad_magic {c.bad_magic} bad_crc {c.bad_crc} "
                f"seq_gaps {c.seq_gaps} rx_overrun {c.rx_overrun} dropped_closed {c.rx_dropped_closed}")
        for err in b.errors[:8]:
            print(f"  ERROR {err}")
        ok &= not b.errors
    print("cosim_mculink: PASS" if ok else "cosim_mculink: FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
