"""scripts/fetch_stm32_deps.py without the network: the installed deps verify (skip when absent), and the install
path's rules on synthetic archives -- a tarball whose bytes differ from the pin but whose content matches is
accepted with a warning, different content is refused, unsafe zip members are refused, nothing is overwritten."""

from __future__ import annotations

import importlib.util
import io
import sys
import tarfile
import zipfile
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest

REPO = Path(__file__).resolve().parents[1]


def _load():
    spec = importlib.util.spec_from_file_location("fetch_stm32_deps_tests", REPO / "scripts" / "fetch_stm32_deps.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules["fetch_stm32_deps_tests"] = mod
    spec.loader.exec_module(mod)
    return mod


F = _load()


def test_pins():
    names = {d.top for d in F.DEPS}
    assert names == {"xpack-arm-none-eabi-gcc-15.2.1-1.1", "tinyusb-0.21.0", "cmsis-device-g4-1.2.6", "CMSIS_6-6.4.0"}
    x = next(d for d in F.DEPS if d.kind == "zip")
    assert x.size == 335_571_206 and x.sha256.startswith("bae6a3d1") and x.sha_url.endswith(".zip.sha")
    assert all(len(d.sha256) == 64 and d.url.startswith("https://github.com/") for d in F.DEPS)


def test_installed_deps_verify():
    if not all(d.dest().is_dir() for d in F.DEPS):
        pytest.skip("STM32 deps not installed (STM32_DEPS_DIR; scripts/fetch_stm32_deps.py)")
    for d in F.DEPS:
        ok, msg = F.verify(d, deep=False)
        assert ok, msg


def _tar(files: dict[str, bytes], top: str, level: int = 9) -> bytes:
    buf = io.BytesIO()
    with tarfile.open(fileobj=buf, mode="w:gz", compresslevel=level) as t:
        for name, data in files.items():
            info = tarfile.TarInfo(f"{top}/{name}")
            info.size = len(data)
            t.addfile(info, io.BytesIO(data))
    return buf.getvalue()


@pytest.fixture
def fake(tmp_path, monkeypatch):
    deps = tmp_path / "deps"
    monkeypatch.setattr(F, "DP", SimpleNamespace(get=lambda k: str(tmp_path / "gcc"), stm32_deps_dir=lambda: deps))
    files = {"LICENSE": b"MIT\n", "src/a.c": b"int a;\n"}
    src = tmp_path / "ref" / "lib-1.0"
    for name, data in files.items():
        (src / name).parent.mkdir(parents=True, exist_ok=True)
        (src / name).write_bytes(data)
    n, h = F.tree_hash(src)
    arch = tmp_path / "arch"
    arch.mkdir()
    blob = _tar(files, "lib-1.0")
    (arch / "1.0.tar.gz").write_bytes(blob)
    dep = F.Dep("lib 1.0", "MIT", "https://github.com/x/lib/archive/refs/tags/1.0.tar.gz",
                F.hashlib.sha256(blob).hexdigest(), None, "tar.gz", "lib-1.0", ("LICENSE",), n, h)
    return SimpleNamespace(dep=dep, arch=arch, deps=deps, files=files)


def test_install_from_archive(fake):
    ok, msg = F.install(fake.dep, fake.arch, allow_download=False)
    assert ok and "WARNING" not in msg and F.verify(fake.dep, True)[0]
    ok, msg = F.install(fake.dep, fake.arch, allow_download=False)
    assert not ok and "nothing overwritten" in msg


def test_regenerated_tarball_with_the_same_content_is_accepted(fake):
    (fake.arch / "1.0.tar.gz").write_bytes(_tar(fake.files, "lib-1.0", level=1))  # other gzip bytes
    ok, msg = F.install(fake.dep, fake.arch, allow_download=False)
    assert ok and "WARNING" in msg and "content is identical" in msg


def test_different_content_is_refused(fake):
    (fake.arch / "1.0.tar.gz").write_bytes(_tar({**fake.files, "src/a.c": b"int b;\n"}, "lib-1.0"))
    ok, msg = F.install(fake.dep, fake.arch, allow_download=False)
    assert not ok and "CONTENT DIFFERS" in msg and not (fake.deps / "lib-1.0").exists()


def test_unsafe_zip_member_is_refused(tmp_path):
    z = tmp_path / "evil.zip"
    with zipfile.ZipFile(z, "w") as f:
        f.writestr("../outside.txt", b"x")
    with pytest.raises(RuntimeError, match="unsafe member"):
        F._safe_zip_extract(z, tmp_path / "out")
    assert not (tmp_path / "outside.txt").exists()


def test_no_archive_no_network(fake, tmp_path):
    dep = replace(fake.dep, top="other-2.0")
    ok, msg = F.install(dep, tmp_path / "empty", allow_download=False)
    assert not ok and "--download" in msg
