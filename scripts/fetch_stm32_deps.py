#!/usr/bin/env python3
"""Check -- and on request fetch -- the pinned toolchain and libraries of firmware/stm32.

    python scripts/fetch_stm32_deps.py                    # verify what is installed (no network, the default)
    python scripts/fetch_stm32_deps.py --deep             # ... and hash the whole xPack toolchain tree (~20 s)
    python scripts/fetch_stm32_deps.py --download         # fetch, verify and unpack whatever is missing
    python scripts/fetch_stm32_deps.py --archives DIR     # unpack what is missing from archives already in DIR

Locations (glonass/devpaths.py): ARM_GCC_DIR (default ~/arm-toolchain/xpack-arm-none-eabi-gcc-15.2.1-1.1) and
STM32_DEPS_DIR (default ~/stm32-deps, holding the three source trees).  Pinned:

  xPack arm-none-eabi-gcc 15.2.1-1.1, win32-x64 zip    sha256 bae6a3d1...fd93ea, 335,571,206 bytes (GPL / various,
                                                        the toolchain only builds the image)
  TinyUSB 0.21.0 (MIT)                    GitHub tag tarball, sha256 b7cdf35c...23ba01
  STMicroelectronics cmsis-device-g4 v1.2.6 (Apache-2.0)  tag tarball, sha256 a150d4b3...8bb4c
  ARM CMSIS_6 v6.4.0 (Apache-2.0)          tag tarball, sha256 3f8ccae0...fa02

Verification: an installed tree is accepted when its marker files exist and its *tree hash* (sha256 over the
sorted lines "relative/path NUL sha256(file)") matches the one recorded here.
GitHub's tag tarballs are generated on the fly and are not guaranteed to be byte-stable: when a downloaded
tarball's sha256 differs from the pin, the archive is unpacked into a scratch directory anyway and accepted only
if the unpacked tree hash matches (the CONTENT is pinned, not the gzip stream) -- otherwise nothing is
installed and both hashes are printed.  The xPack zip is a release asset and must match its sha256 exactly (the
.sha file xPack publishes next to it is fetched as a cross-check).

Safety: archives go to a fresh, empty scratch directory; tar members are unpacked with the 'data' filter, zip
members are checked for absolute paths and '..'; nothing from an archive is ever executed, imported or loaded
by this script.  Standard library only.  Exit status 0 when everything is present and verified.
"""

from __future__ import annotations

import argparse
import hashlib
import importlib.util
import shutil
import sys
import tarfile
import tempfile
import urllib.request
import zipfile
from dataclasses import dataclass
from pathlib import Path, PurePosixPath

REPO = Path(__file__).resolve().parents[1]


def _devpaths():
    spec = importlib.util.spec_from_file_location("glonass_devpaths_fetch", REPO / "glonass" / "devpaths.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


DP = _devpaths()


@dataclass(frozen=True)
class Dep:
    name: str
    license: str
    url: str
    sha256: str
    size: int | None  # bytes, when the publisher states it
    kind: str  # "zip" | "tar.gz"
    top: str  # the archive's top-level directory = the installed directory's name
    markers: tuple[str, ...]
    tree_files: int
    tree_sha256: str
    deep_only: bool = False  # tree hash only with --deep (large)
    sha_url: str | None = None

    def dest(self) -> Path:
        if self.top.startswith("xpack-arm-none-eabi-gcc"):
            return Path(DP.get("ARM_GCC_DIR"))
        return DP.stm32_deps_dir() / self.top


XPACK = "https://github.com/xpack-dev-tools/arm-none-eabi-gcc-xpack/releases/download/v15.2.1-1.1/"
DEPS = (
    Dep("xPack arm-none-eabi-gcc 15.2.1-1.1 (win32-x64)", "GPL-3.0 and others (toolchain)",
        XPACK + "xpack-arm-none-eabi-gcc-15.2.1-1.1-win32-x64.zip",
        "bae6a3d1667697ce750c3b13d6d26d80973ecedc2cc87bf04869e83447fd93ea", 335_571_206, "zip",
        "xpack-arm-none-eabi-gcc-15.2.1-1.1",
        ("bin/arm-none-eabi-gcc.exe", "bin/arm-none-eabi-objcopy.exe", "bin/arm-none-eabi-size.exe",
         "arm-none-eabi/include/stdint.h"),
        5794, "fa45a2464c626eabcdb3dcbf1687dcf5d5ec23afddac6958bedde354391a2c78", deep_only=True,
        sha_url=XPACK + "xpack-arm-none-eabi-gcc-15.2.1-1.1-win32-x64.zip.sha"),
    Dep("TinyUSB 0.21.0", "MIT", "https://github.com/hathach/tinyusb/archive/refs/tags/0.21.0.tar.gz",
        "b7cdf35c5ccefb0f61640aff94a732ab4ebcb21498201e4a161545891b23ba01", None, "tar.gz", "tinyusb-0.21.0",
        ("LICENSE", "src/tusb.h", "src/class/cdc/cdc_device.c", "src/portable/st/stm32_fsdev/dcd_stm32_fsdev.c"),
        2557, "4d3d9034a923e4081e45ac416692a2b62557ba331ec95408469f3c802d6320f3"),
    Dep("STM32CubeG4 CMSIS device v1.2.6", "Apache-2.0",
        "https://github.com/STMicroelectronics/cmsis-device-g4/archive/refs/tags/v1.2.6.tar.gz",
        "a150d4b334610d8d8445385e9104d08aa7ae8c4e443b2a7dc6f19c9711d8bb4c", None, "tar.gz", "cmsis-device-g4-1.2.6",
        ("LICENSE.md", "Include/stm32g4xx.h", "Include/stm32g474xx.h", "Include/stm32g473xx.h"),
        99, "76f26443cf205a0f8f9815f75a775edc5614b8c5948697e542379c9e98f28378"),
    Dep("ARM CMSIS_6 v6.4.0", "Apache-2.0", "https://github.com/ARM-software/CMSIS_6/archive/refs/tags/v6.4.0.tar.gz",
        "3f8ccae0c7f8ec2e1db2b671ddd1f5d97f5b42558ca7b15fff337c43d813fa02", None, "tar.gz", "CMSIS_6-6.4.0",
        ("LICENSE", "CMSIS/Core/Include/core_cm4.h", "CMSIS/Core/Include/cmsis_gcc.h"),
        796, "cc5c3740dd10157a1dc77655ca086e99f9f12cf03387aca1b0801b13a1202364"),
)


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for block in iter(lambda: f.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def tree_hash(root: Path) -> tuple[int, str]:
    """(number of regular files, sha256 over the sorted 'relpath NUL sha256' lines)."""
    files = sorted((p for p in root.rglob("*") if p.is_file() and not p.is_symlink()),
                   key=lambda p: p.relative_to(root).as_posix())
    h = hashlib.sha256()
    for p in files:
        h.update(f"{p.relative_to(root).as_posix()}\0{sha256_file(p)}\n".encode())
    return len(files), h.hexdigest()


def verify(dep: Dep, deep: bool) -> tuple[bool, str]:
    root = dep.dest()
    if not root.is_dir():
        return False, f"missing: {root}"
    missing = [m for m in dep.markers if not (root / m).is_file()]
    if missing:
        return False, f"{root}: missing {', '.join(missing)}"
    if dep.deep_only and not deep:
        return True, f"{root}: present (markers only; --deep hashes the tree)"
    n, h = tree_hash(root)
    if (n, h) != (dep.tree_files, dep.tree_sha256):
        return False, (f"{root}: tree hash {h} over {n} files, pinned {dep.tree_sha256} over {dep.tree_files} -- "
                       "modified or a different version")
    return True, f"{root}: tree verified ({n} files)"


def _safe_zip_extract(archive: Path, into: Path) -> None:
    with zipfile.ZipFile(archive) as z:
        for info in z.infolist():
            p = PurePosixPath(info.filename)
            if p.is_absolute() or ".." in p.parts or ":" in info.filename:
                raise RuntimeError(f"{archive.name}: unsafe member {info.filename!r}")
        z.extractall(into)


def _extract(dep: Dep, archive: Path, scratch: Path) -> Path:
    out = scratch / "unpacked"
    out.mkdir()
    if dep.kind == "zip":
        _safe_zip_extract(archive, out)
    else:
        with tarfile.open(archive, "r:gz") as t:
            t.extractall(out, filter="data")
    top = out / dep.top
    if not top.is_dir():
        raise RuntimeError(f"{archive.name}: no top-level directory {dep.top}/ (found {[p.name for p in out.iterdir()]})")
    return top


def _download(url: str, to: Path) -> None:
    print(f"  downloading {url}")
    with urllib.request.urlopen(url, timeout=60) as r, open(to, "wb") as f:  # noqa: S310 (pinned https URLs)
        shutil.copyfileobj(r, f, 1 << 20)


def install(dep: Dep, archives: Path | None, allow_download: bool) -> tuple[bool, str]:
    dest = dep.dest()
    if dest.exists():
        return False, f"{dest} exists but does not verify: remove or rename it first (nothing overwritten)"
    fname = dep.url.rsplit("/", 1)[1]
    with tempfile.TemporaryDirectory(prefix="stm32deps_") as tmp:
        scratch = Path(tmp)
        archive = scratch / "download" / fname
        archive.parent.mkdir()
        local = archives / fname if archives else None
        if local and local.is_file():
            shutil.copyfile(local, archive)
        elif allow_download:
            _download(dep.url, archive)
        else:
            return False, f"not installed and no archive {fname} (use --download or --archives DIR)"
        size, digest = archive.stat().st_size, sha256_file(archive)
        if dep.size is not None and size != dep.size:
            return False, f"{fname}: {size} bytes, the publisher states {dep.size}: refused"
        if dep.sha_url and allow_download:
            sha_file = scratch / "download" / (fname + ".sha")
            _download(dep.sha_url, sha_file)
            published = sha_file.read_text(encoding="ascii", errors="replace").split()[0].lower()
            if published != dep.sha256:
                return False, f"{fname}: the published .sha says {published}, the pin {dep.sha256}: refused"
        if digest != dep.sha256 and dep.kind == "zip":
            return False, f"{fname}: sha256 {digest}, pinned {dep.sha256}: refused (release assets are byte-stable)"
        top = _extract(dep, archive, scratch)
        n, h = tree_hash(top)
        if (n, h) != (dep.tree_files, dep.tree_sha256):
            return False, (f"{fname}: archive sha256 {digest} (pinned {dep.sha256}); unpacked tree {h} over {n} files "
                           f"(pinned {dep.tree_sha256} over {dep.tree_files}): CONTENT DIFFERS -- refused, nothing "
                           "installed.  Check the release / tag by hand before changing the pins.")
        note = "" if digest == dep.sha256 else (f" (WARNING: tarball sha256 {digest} differs from the pin -- GitHub "
                                                "regenerated the archive -- but the unpacked content is identical)")
        dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.move(str(top), str(dest))
    return True, f"installed {dest}{note}"


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--deep", action="store_true", help="also hash the whole toolchain tree")
    ap.add_argument("--download", action="store_true", help="fetch what is missing from the pinned URLs")
    ap.add_argument("--archives", type=Path, help="a directory with already downloaded archives")
    a = ap.parse_args(argv)
    ok = True
    for dep in DEPS:
        good, msg = verify(dep, a.deep)
        if not good and (a.download or a.archives) and not dep.dest().exists():
            good, msg = install(dep, a.archives, a.download)
            if good:
                good, msg2 = verify(dep, True)
                msg += "; " + msg2
        print(f"{'OK  ' if good else 'FAIL'} {dep.name} [{dep.license}]: {msg}")
        ok &= good
    print("fetch_stm32_deps: all pinned dependencies verified" if ok else
          "fetch_stm32_deps: missing or unverified dependencies (see above)")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
