# Presence of this file at the project root puts the root on sys.path for
# pytest's default "prepend" import mode, so `import glonass` works without an
# editable install.
#
# Test tiers (pyproject.toml addopts has -m "not slow"):
#   pytest                    default tier: about an hour with every toolchain, 5 minutes without any
#   pytest -m slow            only the slow tier (long end-to-end runs, several hours in total)
#   GLONASS_SLOW=1 pytest     both tiers
import os
import re


def pytest_configure(config):
    # GLONASS_SLOW=1 means "everything": drop the default "not slow" deselection.  An explicit
    # -m on the command line is left alone.
    if os.environ.get("GLONASS_SLOW") == "1" and (config.option.markexpr or "") == "not slow":
        config.option.markexpr = ""


# Optional toolchains.  Tests that build a firmware DLL take the ``mingw_gcc`` fixture (or use
# ``requires_mingw`` as a mark) so a PC without the xPack mingw-w64 gcc skips them instead of
# erroring.  Location: MINGW_GCC_DIR (glonass/devpaths.py).
import pytest  # noqa: E402

from glonass import devpaths  # noqa: E402

MINGW_GCC = devpaths.mingw_gcc_bin() / "x86_64-w64-mingw32-gcc.exe"
MINGW_SKIP_REASON = "mingw-w64 gcc not installed (MINGW_GCC_DIR)"
requires_mingw = pytest.mark.skipif(not MINGW_GCC.exists(), reason=MINGW_SKIP_REASON)


@pytest.fixture(scope="session")
def mingw_gcc():
    if not MINGW_GCC.exists():
        pytest.skip(MINGW_SKIP_REASON)
    return MINGW_GCC


# Coverage lost to a missing toolchain or build output is reported, not silent: on a fresh machine whole
# layers (RTL, firmware DLL, RISC-V images) are skipped.  Every such skip is listed at the end of the
# run; GLONASS_STRICT_SKIPS=1 turns them into failures (use it on the machine that is supposed to have
# everything).
_LOST_COVERAGE = re.compile(
    r"not installed|not found|not available|unavailable|no host C compiler|no gcc|no RISC-V|"
    r"not built|not generated|not present|no firmware/gnss images built", re.I)
_lost: list[tuple[str, str]] = []


def _skip_reason(report) -> str:
    lr = report.longrepr
    if isinstance(lr, tuple) and len(lr) == 3:
        return str(lr[2]).removeprefix("Skipped: ")
    return str(lr)


@pytest.hookimpl(hookwrapper=True)
def pytest_runtest_makereport(item, call):
    outcome = yield
    report = outcome.get_result()
    if report.skipped and not hasattr(report, "wasxfail"):
        reason = _skip_reason(report)
        if _LOST_COVERAGE.search(reason):
            _lost.append((report.nodeid, reason))
            if os.environ.get("GLONASS_STRICT_SKIPS") == "1":
                report.outcome = "failed"
                report.longrepr = f"GLONASS_STRICT_SKIPS=1: coverage lost: {reason}"


def pytest_terminal_summary(terminalreporter):
    if not _lost:
        return
    by_reason: dict[str, int] = {}
    for _nodeid, reason in _lost:
        by_reason[reason] = by_reason.get(reason, 0) + 1
    terminalreporter.section("coverage lost to missing toolchains / build outputs")
    for reason, n in sorted(by_reason.items(), key=lambda kv: -kv[1]):
        terminalreporter.write_line(f"{n:4d} skipped: {reason}")
    terminalreporter.write_line("(GLONASS_STRICT_SKIPS=1 makes these failures)")
