"""Machine-specific locations (build root and toolchains), in one place.

Every path that depends on the PC the project is built on is resolved here, from an environment
variable if it is set, else from a default under the home directory (``~``).  Standard library only:
``gateware/build.py`` and the LiteX scripts load this file by path (importlib
``spec_from_file_location``) from interpreters that may not have numpy, so it must not import the
rest of ``glonass``.

=====================  ===================================================================  ==========================
Environment variable   Default                                                              What
=====================  ===================================================================  ==========================
GLONASS_BUILD_ROOT     ~/glonass-build                                                      every build output, log,
                                                                                            report and scenario
                                                                                            (no spaces: LiteX and make
                                                                                            cannot handle them)
OSS_CAD_SUITE          ~/oss-cad-suite/oss-cad-suite                                        yosys, nextpnr-ecp5,
                                                                                            ecppack, iverilog, vvp
RISCV_GCC_DIR          ~/riscv-toolchain/xpack-riscv-none-elf-gcc-15.2.0-1                   riscv-none-elf-gcc (bin/)
MINGW_GCC_DIR          ~/host-toolchain/xpack-mingw-w64-gcc-15.2.0-2                         host gcc for the firmware
                                                                                            DLLs the tests load (bin/)
XPACK_BUILD_TOOLS_DIR  ~/riscv-toolchain/xpack-windows-build-tools-4.4.1-3                   GNU make + busybox (bin/)
LITEX_ENV              ~/litex-env                                                          the LiteX Python venv
LITEX_SRC_ROOT         ~/litex                                                              the LiteX checkouts
ARM_GCC_DIR            ~/arm-toolchain/xpack-arm-none-eabi-gcc-15.2.1-1.1                    arm-none-eabi-gcc for
                                                                                            firmware/stm32 (bin/)
STM32_DEPS_DIR         ~/stm32-deps                                                         tinyusb-0.21.0,
                                                                                            cmsis-device-g4-1.2.6,
                                                                                            CMSIS_6-6.4.0
                                                                                            (scripts/fetch_stm32_deps.py)
=====================  ===================================================================  ==========================

``GLONASS_BUILD`` (the name ``gateware/litex/env.sh`` exported before) is accepted as an alias of
``GLONASS_BUILD_ROOT``, and ``LITEX_VENV`` as an alias of ``LITEX_ENV``.

    python -m glonass.devpaths          # print the resolved locations and whether they exist
"""

from __future__ import annotations

import os
from pathlib import Path

# Defaults: the same layout under any user's home directory
HOME = Path.home()
DEFAULTS = {
    "GLONASS_BUILD_ROOT": (HOME / "glonass-build").as_posix(),
    "OSS_CAD_SUITE": (HOME / "oss-cad-suite" / "oss-cad-suite").as_posix(),
    "RISCV_GCC_DIR": (HOME / "riscv-toolchain" / "xpack-riscv-none-elf-gcc-15.2.0-1").as_posix(),
    "MINGW_GCC_DIR": (HOME / "host-toolchain" / "xpack-mingw-w64-gcc-15.2.0-2").as_posix(),
    "XPACK_BUILD_TOOLS_DIR": (HOME / "riscv-toolchain" / "xpack-windows-build-tools-4.4.1-3").as_posix(),
    "LITEX_ENV": (HOME / "litex-env").as_posix(),
    "LITEX_SRC_ROOT": (HOME / "litex").as_posix(),
    "ARM_GCC_DIR": (HOME / "arm-toolchain" / "xpack-arm-none-eabi-gcc-15.2.1-1.1").as_posix(),
    "STM32_DEPS_DIR": (HOME / "stm32-deps").as_posix(),
}
ALIASES = {"GLONASS_BUILD_ROOT": ("GLONASS_BUILD",), "LITEX_ENV": ("LITEX_VENV",)}


def get(name: str) -> str:
    """The value of one variable: the environment (or an alias), else the default."""
    for n in (name, *ALIASES.get(name, ())):
        v = os.environ.get(n)
        if v:
            return v
    return DEFAULTS[name]


def build_root() -> Path:
    return Path(get("GLONASS_BUILD_ROOT"))


def build(*parts: str) -> Path:
    """A path under the build root, e.g. ``build("carrier_live48", "gateware", "glonass_soc.bit")``."""
    return build_root().joinpath(*parts)


def oss_cad_suite() -> Path:
    return Path(get("OSS_CAD_SUITE"))


def riscv_gcc_bin() -> Path:
    return Path(get("RISCV_GCC_DIR")) / "bin"


def mingw_gcc_bin() -> Path:
    return Path(get("MINGW_GCC_DIR")) / "bin"


def xpack_make_bin() -> Path:
    return Path(get("XPACK_BUILD_TOOLS_DIR")) / "bin"


def litex_env() -> Path:
    return Path(get("LITEX_ENV"))


def litex_python() -> Path:
    return litex_env() / "Scripts" / "python.exe"


def arm_gcc_bin() -> Path:
    return Path(get("ARM_GCC_DIR")) / "bin"


def stm32_deps_dir() -> Path:
    return Path(get("STM32_DEPS_DIR"))


if __name__ == "__main__":
    for key in DEFAULTS:
        val = get(key)
        src = "env" if any(os.environ.get(n) for n in (key, *ALIASES.get(key, ()))) else "default"
        print(f"{key:22s} {val}  ({src}, {'exists' if Path(val).exists() else 'MISSING'})")
