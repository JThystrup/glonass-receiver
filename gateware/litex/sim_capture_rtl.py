#!/usr/bin/env python3
"""RTL-level simulation of cores/glonass.py SampleCapture together with the real capture_stream.v.

Run with the LiteX venv (migen/litedram live there, not in the repo .venv) and iverilog on PATH
(OSS CAD Suite):

    <litex-env>/Scripts/python.exe gateware/litex/sim_capture_rtl.py

tests/test_litex_soc.py runs it when both exist.  The Migen SampleCapture is converted to Verilog
(null sink, and a LiteDRAM native write port driven by the testbench with random back-pressure)
and simulated with iverilog against gateware/rtl/{capture_stream,adc_capture,async_fifo,
test_pattern}.v, test-pattern source with no CLKOUT (no RF module fitted).  Cases:

  restart   a running pattern capture is restarted at 20 cycle phases (2 x every phase mod 10 of
            the 10-cycle word period); the new capture must finish with first = 0x76543210,
            checksum = pattern_checksum(n), stream_errors 0, bytes_written = 2n, lossy 0
            (a stale word of the old capture must not become word 0);
  stall     the sink stalls for 6000 cycles (> the 512-word FIFO) in a 10000-word capture; the
            capture must still finish (busy 0, done 1), with overflow and lossy set and
            bytes_written / 2 + dropped words = n;
  badbase   a start with an invalid base while a capture runs must leave that capture intact;
  sdram     the restart and stall cases through the LiteDRAM DMA writer (native port, random
            cmd/wdata ready): memory holds the pattern at done, and words of the old capture still
            inside the DMA writer at a restart are not counted for the new one.

Prints "sim_capture_rtl: PASS" and exits 0 when every case passes.
"""

from __future__ import annotations

import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path
from types import SimpleNamespace

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
sys.path.insert(0, str(HERE))

import memmap  # noqa: E402

RTL = ("capture_stream.v", "adc_capture.v", "async_fifo.v", "test_pattern.v")


def generate(out: Path, sdram: bool) -> None:
    from migen import Module, Signal
    from migen.fhdl import verilog

    from cores.glonass import SampleCapture

    pads = SimpleNamespace(**{n: Signal(name=n) for n in ("adc_i1", "adc_i0", "adc_q1", "adc_q0")})
    clk_adc = Signal(name="clk_adc")
    cp = Signal(name="clkout_present")
    port = None
    if sdram:
        from litedram.common import LiteDRAMNativePort

        port = LiteDRAMNativePort("write", address_width=24, data_width=16)
    c = SampleCapture(pads, clk_adc, port, cp, fifo_depth=512, bram_bytes=0)
    names = {
        c._control.storage: "ctl_storage", c._control.re: "ctl_stb",
        c._base.storage: "base_storage", c._length.storage: "len_storage",
        c._status.fields.busy: "st_busy", c._status.fields.done: "st_done", c._status.fields.error: "st_error",
        c._status.fields.overflow: "st_ovf", c._status.fields.lossy: "st_lossy",
        c._words.status: "words", c._bytes_written.status: "bytes_written", c._drops.status: "drops",
        c._first.status: "first", c._checksum.status: "checksum", c._stream_errors.status: "stream_errors",
        c.sink_stall: "sink_stall",
    }
    if sdram:
        names.update({port.cmd.valid: "cmd_valid", port.cmd.ready: "cmd_ready", port.cmd.addr: "cmd_addr",
                      port.wdata.valid: "wdata_valid", port.wdata.ready: "wdata_ready",
                      port.wdata.data: "wdata_data"})
    for sig, n in names.items():
        sig.name_override = n
    ios = set(names) | {pads.adc_i1, pads.adc_i0, pads.adc_q1, pads.adc_q0, clk_adc, cp}
    top = Module()
    top.submodules.c = c
    top.comb += c._control._fragment.comb  # CSRStorage pulse fields: storage & re
    verilog.convert(top, ios=ios, name="dut").write(str(out))


TB_COMMON = r"""
`timescale 1ns/1ps
module tb;
  reg clk = 0; always #10.4166 clk = ~clk;
  reg rst = 1;
  reg [3:0] ctl = 0; reg stb = 0;
  reg [31:0] base = 32'h40400000, len = 400;
  reg stall = 0;
  wire busy, done, err, ovf, lossy;
  wire [31:0] words, bw, drops, first, cks, serr;
  integer fails = 0;
  function [31:0] pat_cks(input [31:0] n);
    reg [31:0] s; integer i;
    begin s = (n >> 2) * (32'h3210 + 32'h7654 + 32'hBA98 + 32'hFEDC);
      for (i = 0; i < (n & 3); i = i + 1) s = s + ((i == 0) ? 32'h3210 : (i == 1) ? 32'h7654 : 32'hBA98);
      pat_cks = s; end
  endfunction
  task pulse(input [3:0] v); begin @(negedge clk); ctl = v; stb = 1; @(negedge clk); stb = 0; ctl = 4'b0100; end endtask
  task wait_idle(input integer lim, output integer t);
    begin t = 0; while (busy && t < lim) begin @(posedge clk); t = t + 1; end end
  endtask
"""

TB_DUT_NULL = r"""
  dut u(.adc_i1(1'b0), .adc_i0(1'b0), .adc_q1(1'b0), .adc_q0(1'b0), .clk_adc(1'b0), .clkout_present(1'b0),
        .ctl_storage(ctl), .ctl_stb(stb), .base_storage(base), .len_storage(len), .sink_stall(stall),
        .st_busy(busy), .st_done(done), .st_error(err), .st_ovf(ovf), .st_lossy(lossy), .words(words),
        .bytes_written(bw), .drops(drops), .first(first), .checksum(cks), .stream_errors(serr),
        .sys_clk(clk), .sys_rst(rst));
  task mem_ok(input integer n, output integer ok); begin ok = 1; end endtask
  task mem_clear; begin end endtask
"""

TB_DUT_SDRAM = r"""
  wire cmd_valid, wdata_valid; wire [23:0] cmd_addr; wire [15:0] wdata_data;
  reg cmd_ready = 0, wdata_ready = 0, hold = 0;
  reg [31:0] lfsr = 32'h1234_5678;
  always @(posedge clk) begin
    lfsr <= {lfsr[30:0], lfsr[31] ^ lfsr[21] ^ lfsr[1] ^ lfsr[0]};
    cmd_ready <= ~hold & lfsr[3];
    wdata_ready <= ~hold & lfsr[7];
  end
  dut u(.adc_i1(1'b0), .adc_i0(1'b0), .adc_q1(1'b0), .adc_q0(1'b0), .clk_adc(1'b0), .clkout_present(1'b0),
        .ctl_storage(ctl), .ctl_stb(stb), .base_storage(base), .len_storage(len), .sink_stall(stall),
        .st_busy(busy), .st_done(done), .st_error(err), .st_ovf(ovf), .st_lossy(lossy), .words(words),
        .bytes_written(bw), .drops(drops), .first(first), .checksum(cks), .stream_errors(serr),
        .cmd_valid(cmd_valid), .cmd_ready(cmd_ready), .cmd_addr(cmd_addr),
        .wdata_valid(wdata_valid), .wdata_ready(wdata_ready), .wdata_data(wdata_data),
        .sys_clk(clk), .sys_rst(rst));
  // memory model: command addresses queue up, data beats pop them in order
  reg [15:0] mem [0:16383];
  reg [23:0] aq [0:63];
  integer ah = 0, at = 0, k;
  initial for (k = 0; k < 16384; k = k + 1) mem[k] = 16'hDEAD;
  always @(posedge clk) begin
    if (cmd_valid & cmd_ready) begin aq[ah % 64] = cmd_addr; ah = ah + 1; end
    if (wdata_valid & wdata_ready) begin
      if (at >= ah) begin $display("FAIL: data beat without a command"); fails = fails + 1; end
      mem[(aq[at % 64] - 24'h200000) & 16383] = wdata_data; at = at + 1;
    end
  end
  task mem_clear; integer i; begin for (i = 0; i < 16384; i = i + 1) mem[i] = 16'hDEAD; end endtask
  task mem_ok(input integer n, output integer ok);
    integer i; reg [15:0] w;
    begin ok = 1;
      for (i = 0; i < n; i = i + 1) begin
        w = (i % 4 == 0) ? 16'h3210 : (i % 4 == 1) ? 16'h7654 : (i % 4 == 2) ? 16'hBA98 : 16'hFEDC;
        if (mem[i] !== w) ok = 0;
      end
    end
  endtask
"""

TB_BODY = r"""
  integer ph, t, ok, restarts_bad, n_pass;
  initial begin
    restarts_bad = 0;
    repeat (20) @(posedge clk); rst = 0; repeat (5) @(posedge clk);
    // ---- restart a running capture at 20 phases ----
    for (ph = 0; ph < 20; ph = ph + 1) begin
      len = 40000; pulse(4'b0101);
      repeat (600 + ph) @(posedge clk);
      len = 400; pulse(4'b0101);                 // restart while busy
      mem_clear;                                 // every new word must be in memory at done
      wait_idle(20000, t);
      mem_ok(100, ok);
      if (busy || !done || first !== 32'h76543210 || cks !== pat_cks(100) || serr !== 0 || bw !== 200 ||
          lossy || !ok) begin
        restarts_bad = restarts_bad + 1;
        $display("FAIL restart phase %0d: busy=%0d done=%0d first=%08x cks=%08x/%08x serr=%0d bw=%0d lossy=%0d mem=%0d",
                 ph, busy, done, first, cks, pat_cks(100), serr, bw, lossy, ok);
      end
      repeat (50) @(posedge clk);
    end
    if (restarts_bad) fails = fails + 1; else $display("restart: 20/20 phases ok");
    // ---- sink stall longer than the FIFO ----
    len = 40000; pulse(4'b0101);
    repeat (2000) @(posedge clk);
    `STALL_ON
    repeat (6000) @(posedge clk);
    `STALL_OFF
    wait_idle(400000, t);
    if (busy || !done || !ovf || !lossy || bw >= 20000 || (bw / 2 + drops / 2) !== 10000) begin
      fails = fails + 1;
      $display("FAIL stall: busy=%0d done=%0d ovf=%0d lossy=%0d bw=%0d drops=%0d", busy, done, ovf, lossy, bw, drops);
    end else $display("stall: finished, %0d words written + %0d dropped = 10000, lossy set", bw / 2, drops / 2);
    // ---- a clean capture right after clears lossy ----
    len = 400; pulse(4'b0101); wait_idle(20000, t);
    if (busy || !done || lossy || cks !== pat_cks(100) || bw !== 200) begin
      fails = fails + 1; $display("FAIL after-stall capture: lossy=%0d bw=%0d", lossy, bw);
    end else $display("after stall: clean capture, lossy clear");
    // ---- bad-base start while a capture runs ----
    len = 4000; pulse(4'b0101);
    repeat (1500) @(posedge clk);
    base = 32'h40000000; pulse(4'b0101); base = 32'h40400000;   // below CAPTURE_BASE: rejected
    if (!err || !busy) begin fails = fails + 1; $display("FAIL badbase: err=%0d busy=%0d", err, busy); end
    wait_idle(40000, t);
    mem_ok(1000, ok);
    if (busy || !done || cks !== pat_cks(1000) || first !== 32'h76543210 || bw !== 2000 || serr !== 0 || !ok) begin
      fails = fails + 1;
      $display("FAIL badbase: busy=%0d done=%0d cks=%08x/%08x bw=%0d serr=%0d mem=%0d", busy, done, cks, pat_cks(1000), bw, serr, ok);
    end else $display("badbase: rejected start left the running capture intact");
    if (fails == 0) $display("TB PASS"); else $display("TB FAIL %0d", fails);
    $finish;
  end
endmodule
"""


def find_iverilog() -> tuple[str, str] | None:
    iv = shutil.which("iverilog")
    vvp = shutil.which("vvp")
    if iv and vvp:
        return iv, vvp
    ocs = Path(os.environ.get("OSS_CAD_SUITE") or os.path.expanduser("~/oss-cad-suite/oss-cad-suite"))
    for d in (ocs / "bin",):
        a, b = d / "iverilog.exe", d / "vvp.exe"
        if a.exists() and b.exists():
            return str(a), str(b)
    return None


def run_case(work: Path, sdram: bool, tools) -> bool:
    tag = "sdram" if sdram else "null"
    d = work / tag
    d.mkdir()
    generate(d / "dut.v", sdram)
    for f in RTL:
        shutil.copyfile(REPO / "gateware" / "rtl" / f, d / f)
    if sdram:
        stall = ("`define STALL_ON hold = 1;\n", "`define STALL_OFF hold = 0;\n")
    else:
        stall = ("`define STALL_ON stall = 1;\n", "`define STALL_OFF stall = 0;\n")
    tb = stall[0] + stall[1] + TB_COMMON + (TB_DUT_SDRAM if sdram else TB_DUT_NULL) + TB_BODY
    (d / "tb.v").write_text(tb, encoding="utf-8")
    env = dict(os.environ)
    ocs_lib = Path(tools[0]).parent.parent / "lib"
    env["PATH"] = str(Path(tools[0]).parent) + os.pathsep + str(ocs_lib) + os.pathsep + env.get("PATH", "")
    r = subprocess.run([tools[0], "-g2005", "-o", "sim.vvp", "tb.v", "dut.v", *RTL], cwd=d, env=env,
                       capture_output=True, text=True, timeout=600)
    if r.returncode != 0:
        print(f"[{tag}] iverilog failed:\n{r.stdout}\n{r.stderr}")
        return False
    r = subprocess.run([tools[1], "-n", "sim.vvp"], cwd=d, env=env, capture_output=True, text=True, timeout=1800)
    out = r.stdout + r.stderr
    for line in out.splitlines():
        if line.strip() and not line.startswith("VCD"):
            print(f"[{tag}] {line}")
    return r.returncode == 0 and "TB PASS" in out


def main() -> int:
    tools = find_iverilog()
    if tools is None:
        print("sim_capture_rtl: iverilog/vvp not found (OSS CAD Suite)")
        return 2
    assert memmap.CAPTURE_BASE == 0x40400000
    work = Path(tempfile.mkdtemp(prefix="glonass_caprtl_"))
    try:
        ok = run_case(work, False, tools) and run_case(work, True, tools)
    finally:
        shutil.rmtree(work, ignore_errors=True)
    print("sim_capture_rtl: PASS" if ok else "sim_capture_rtl: FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
