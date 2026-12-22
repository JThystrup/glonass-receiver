"""Correlator engine RTL (gateware/rtl/corr_*.v) vs glonass/correlator_model.py.

Run:  .venv/Scripts/python -m pytest -q -o addopts="" tests/test_corr_rtl.py
Deterministic (seeded scenario). The RTL tests are skipped when iverilog is not installed.
The default run keeps under ~90 s by simulating a slice of the scenario with Icarus, or the
whole 30 ms scenario when an up-to-date Verilator build of the testbench exists in
<build-root>/host_tests/corr/verilator (gateware/sim/corr/run_corr.sh
builds it). The 2 s regression (run_corr.sh end to end, ~5 min) is @slow:
it runs only with GLONASS_SLOW=1 or -m slow.
"""

from __future__ import annotations

import hashlib
import os
import shutil
import subprocess
import sys
from pathlib import Path
from glonass import devpaths  # noqa: E402

import pytest

from glonass import correlator_model as cm

REPO = Path(__file__).resolve().parents[1]
RTL = REPO / "gateware" / "rtl"
SIMD = REPO / "gateware" / "sim" / "corr"
OSS = devpaths.oss_cad_suite()
BUILD = devpaths.build("host_tests", "corr")
MINGW = devpaths.mingw_gcc_bin()
RTL_FILES = ("corr_engine.v", "corr_top.v", "corr_params.vh", "corr_code_rom.vh")

sys.path.insert(0, str(SIMD))
import gen_corr_code_rom  # noqa: E402
import gen_corr_vectors  # noqa: E402


def _slow_enabled(config) -> bool:
    if os.environ.get("GLONASS_SLOW") == "1":
        return True
    expr = config.getoption("-m") or ""
    return "slow" in expr and "not slow" not in expr


@pytest.fixture(autouse=True)
def _gate_slow(request):
    if request.node.get_closest_marker("slow") and not _slow_enabled(request.config):
        pytest.skip("slow: run with -m slow or GLONASS_SLOW=1")


def _env():
    env = dict(os.environ)
    env["PATH"] = os.pathsep.join([str(OSS / "bin"), str(OSS / "lib"), str(MINGW), env.get("PATH", "")])
    env.setdefault("GLONASS_PYTHON", sys.executable)  # run_corr.sh's vector generators need NumPy and SciPy, as this Python has
    return env


def _iverilog():
    return shutil.which("iverilog") or (str(OSS / "bin" / "iverilog.exe") if (OSS / "bin" / "iverilog.exe").exists() else None)


def _src_md5() -> str:
    """Same hash run_corr.sh stores in obj_g*/sources.md5 (cat of the sources in this order)."""
    h = hashlib.md5()
    for f in (RTL / "corr_engine.v", RTL / "corr_top.v", RTL / "corr_params.vh", RTL / "corr_code_rom.vh",
              SIMD / "tb_corr.v"):
        h.update(f.read_bytes())
    return h.hexdigest()


def _verilator_exe(gap_mode: int):
    """A prebuilt Verilator binary of tb_corr, only if run_corr.sh built it from exactly the
    current sources (content hash, so an edit made during a build cannot pass as fresh)."""
    obj = BUILD / "verilator" / f"obj_g{gap_mode}"
    exe, stamp = obj / "Vtb_corr.exe", obj / "sources.md5"
    if not exe.exists() or not stamp.exists():
        return None
    return exe if stamp.read_text().strip() == _src_md5() else None


# ---------------------------------------------------------------------------
# generated include and model-side scenario
# ---------------------------------------------------------------------------
def test_code_rom_include_is_fresh():
    assert (RTL / "corr_code_rom.vh").read_text(encoding="ascii") == gen_corr_code_rom.render()


def test_params_match_model():
    txt = (RTL / "corr_params.vh").read_text(encoding="ascii")
    assert f"32'h{cm.CODE_FCW_MIN:08X}" in txt
    assert f"4'd{cm.MAX_DUMP_EPOCHS}" in txt
    assert "`define CORR_SW    246" in txt and "`define CORR_FW    364" in txt


def test_scenario_is_deterministic_and_covers_corners(tmp_path):
    a = gen_corr_vectors.generate(tmp_path / "a", seconds=0.012, seed=1)
    b = gen_corr_vectors.generate(tmp_path / "b", seconds=0.012, seed=1)
    for k in a:
        assert a[k].read_bytes() == b[k].read_bytes()
    recs = [l.split() for l in a["expected"].read_text().splitlines()]
    chans = {int(r[0]) for r in recs}
    assert chans >= {0, 1, 2, 3, 4, 5, 6, 10, 14}          # all three engines, incl. slot 4 of engine 2
    words = [[int(w, 16) for w in r[1:]] for r in recs]
    n_ep = {(w[0] >> 8) & 0xF for w in words}
    assert {1, 2, 3, 10} <= n_ep                              # multi-epoch dumps and the dump_epochs clamp
    assert any(w[0] & cm.FLAG_FIRST for w in words) and any(w[0] & cm.FLAG_COMMIT for w in words)
    ch3 = [w for r, w in zip(recs, words) if int(r[0]) == 3]
    assert ch3 and ch3[0][12] == cm.CODE_FCW_MIN            # code FCW clamped at LOAD
    ch6 = [w for r, w in zip(recs, words) if int(r[0]) == 6]
    assert ch6 and ch6[1][10] in (511, 512)                   # fastest legal code: ~1 chip per sample
    for w in words:                                          # accumulator bound
        for v in w[1:7]:
            assert abs(cm.from_s24(v)) <= cm.ACC_BOUND
    script = a["script"].read_text()
    assert "SNAP" in script and "DISABLE" in script and "WRITE" in script


# ---------------------------------------------------------------------------
# RTL vs model
# ---------------------------------------------------------------------------
def _run_tb(exe_cmd, vec: Path, nsamp: int, tag: str, env, timeout: int):
    got = vec / f"got_{tag}.txt"
    snap = vec / f"snap_{tag}.txt"
    r = subprocess.run(exe_cmd + [f"+samples={vec.as_posix()}/samples.hex", f"+script={vec.as_posix()}/script.txt",
                                  f"+nsamp={nsamp}", f"+got={got.as_posix()}", f"+snapgot={snap.as_posix()}"],
                       env=env, capture_output=True, text=True, timeout=timeout)
    assert "PASS" in r.stdout and "FAIL" not in r.stdout, r.stdout[-3000:] + r.stderr[-1000:]
    return got, snap


def _compare(vec: Path, got: Path, snap: Path, nsamp: int, full: bool):
    def norm(text):  # simulators write CRLF on Windows
        return [" ".join(l.split()) for l in text.splitlines() if l.strip()]

    exp = [l for l in norm((vec / "expected.txt").read_text()) if int(l.split()[8], 16) <= nsamp]
    got_l = sorted(norm(got.read_text()))
    assert len(exp) > 10 and len(got_l) == len(exp)      # 24 records in the 25 000-sample Icarus slice, 292 in 30 ms
    assert got_l == exp
    if full:
        assert norm(snap.read_text()) == norm((vec / "snap_expected.txt").read_text())


@pytest.mark.skipif(_iverilog() is None, reason="iverilog not installed (OSS_CAD_SUITE, or on the PATH)")
def test_rtl_bit_exact_short(tmp_path):
    """30 ms scenario. Verilator binary (if fresh): all 576 000 samples incl. both snapshots;
    otherwise Icarus over the first 25 000 samples (records only)."""
    vec = tmp_path / "vec"
    gen_corr_vectors.generate(vec, seconds=0.03, seed=1)
    nsamp = int((vec / "meta.txt").read_text().split()[0])
    env = _env()
    vexe = _verilator_exe(0)
    if vexe is not None:
        got, snap = _run_tb([str(vexe)], vec, nsamp, "vl", env, 600)
        _compare(vec, got, snap, nsamp, full=True)
        return
    vvp = tmp_path / "tb.vvp"
    subprocess.run([_iverilog(), "-g2005", "-Wno-timescale", "-I", str(RTL), "-P", "tb_corr.GAP_MODE=0",
                    "-o", str(vvp), str(SIMD / "tb_corr.v"), str(RTL / "corr_top.v"), str(RTL / "corr_engine.v")],
                   check=True, env=env, capture_output=True)
    vvp_exe = shutil.which("vvp", path=env["PATH"]) or "vvp"
    n_short = 25_000
    got, snap = _run_tb([vvp_exe, "-n", str(vvp)], vec, n_short, "iv", env, 600)
    _compare(vec, got, snap, n_short, full=False)


@pytest.mark.skipif(_iverilog() is None, reason="iverilog not installed (OSS_CAD_SUITE, or on the PATH)")
def test_rtl_replay_timing_independent(tmp_path):
    """Random 5..8 clock sample spacing (replay mode) gives the same records as 1-of-5."""
    vexe = _verilator_exe(1)
    if vexe is None:
        pytest.skip("Verilator build of tb_corr GAP_MODE=1 not present or older than the RTL (run gateware/sim/corr/run_corr.sh)")
    vec = tmp_path / "vec"
    gen_corr_vectors.generate(vec, seconds=0.02, seed=3)
    nsamp = int((vec / "meta.txt").read_text().split()[0])
    got, snap = _run_tb([str(vexe)], vec, nsamp, "g1", _env(), 600)
    _compare(vec, got, snap, nsamp, full=True)


@pytest.mark.slow
def test_rtl_bit_exact_2s():
    """The full regression: 2 s of samples, 9 channels, both sample timings (run_corr.sh).
    The script locks its vectors directory, so a concurrent run_corr.sh makes this fail
    fast (exit 2) rather than corrupt the other run's inputs."""
    bash = shutil.which("bash") or "C:/Program Files/Git/bin/bash.exe"
    r = subprocess.run([bash, str(SIMD / "run_corr.sh")], env=_env(), capture_output=True, text=True, timeout=3600)
    assert r.returncode != 2, "vectors directory locked by another run_corr.sh:\n" + r.stdout[-1000:]
    assert "run_corr.sh: ALL PASS" in r.stdout, r.stdout[-4000:] + r.stderr[-2000:]
    assert "==> GAP_MODE=0 PASS" in r.stdout and "==> GAP_MODE=1 PASS" in r.stdout
