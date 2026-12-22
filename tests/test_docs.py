"""The documentation stays true: links resolve, every public page is reachable from the landing page, the things that
change in the code (registers, $PGLNS sentences, options, RTL files, host tools) are documented, and the pages hold no
personal details.  docs/STYLE.md "Keeping it true"."""
from __future__ import annotations

import json
import re
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[1]
DOCS = REPO / "docs"
SECTIONS = ("getting-started", "guides", "hardware", "fpga", "firmware", "software", "testing")
TOP_PAGES = ("README.md", "STYLE.md", "how-it-works.md", "glossary.md", "troubleshooting.md", "faq.md")
# READMEs next to the code, written to the same standard
CODE_READMES = ("README.md", "firmware/README.md", "firmware/gnss/README.md", "firmware/gnss/host/README.md",
                "firmware/stm32/README.md", "gateware/README.md", "gateware/litex/README.md",
                "gateware/litex/glonass_map.md", "gateware/rtl/README.md", "gateware/sim/README.md",
                "gateware/litex/cores/README.md", "gateware/boards/README.md", "gateware/tools/README.md",
                "glonass/README.md", "scripts/README.md", "tests/README.md", "examples/README.md")
# The long-form documents: the same rules, reached through links
LONG_FORM = ("STATUS.md", "CARRIER_BRINGUP.md", "MCU_LINK.md", "FW9_CLOCK_RULE.md", "reference/CORRELATOR_SPEC.md",
             "reference/CORR_RTL.md", "reference/ACQUISITION_DESIGN.md", "reference/SCENARIO_E2E.md")
LINK = re.compile(r"(?<!\\)!?\[[^\]]*\]\(([^)\s]+)(?:\s+\"[^\"]*\")?\)")
FENCE = re.compile(r"^(```|~~~).*?^\1\s*$", re.M | re.S)
INLINE_CODE = re.compile(r"`[^`\n]*`")


def pages() -> list[Path]:
    out = [DOCS / p for p in TOP_PAGES + LONG_FORM if (DOCS / p).exists()]
    for s in SECTIONS:
        out += sorted((DOCS / s).rglob("*.md"))
    return out + [REPO / p for p in CODE_READMES if (REPO / p).exists()]


def links_of(path: Path) -> list[str]:
    text = INLINE_CODE.sub("", FENCE.sub("", path.read_text(encoding="utf-8")))
    return LINK.findall(text)


def anchors_of(path: Path) -> set[str]:
    """GitHub's heading anchors: lower case, punctuation dropped, spaces to hyphens, -1 / -2 on repeats."""
    seen: dict[str, int] = {}
    out = set()
    for ln in FENCE.sub("", path.read_text(encoding="utf-8")).splitlines():
        m = re.match(r"#{1,6}\s+(.*?)\s*#*\s*$", ln)
        if not m:
            continue
        title = re.sub(r"\[([^\]]*)\]\([^)]*\)", r"\1", m.group(1)).replace("`", "").replace("*", "")
        a = re.sub(r"[^\w\- ]", "", title.lower()).replace(" ", "-")
        n = seen.get(a, 0)
        seen[a] = n + 1
        out.add(a if n == 0 else f"{a}-{n}")
    return out


def resolve(page: Path, link: str) -> tuple[Path | None, str]:
    target, _, anchor = link.partition("#")
    if not target:
        return page, anchor
    return (page.parent / target).resolve(), anchor


def is_external(link: str) -> bool:
    return re.match(r"[a-z][a-z0-9+.-]*:", link) is not None


@pytest.mark.parametrize("page", pages(), ids=lambda p: str(p.relative_to(REPO)).replace("\\", "/"))
def test_links_resolve(page):
    bad = []
    for link in links_of(page):
        if is_external(link):
            continue
        target, anchor = resolve(page, link)
        if not target.exists():
            bad.append(link)
        elif anchor and target.suffix == ".md" and anchor not in anchors_of(target):
            bad.append(link + "  (no such heading)")
    assert not bad, f"broken links in {page.relative_to(REPO)}: {bad}"


def test_every_page_is_reachable_from_the_landing_page():
    seen, todo = set(), [DOCS / "README.md"]
    wanted = {p.resolve() for p in pages() if DOCS in p.parents}
    while todo:
        p = todo.pop().resolve()
        if p in seen or not p.exists() or p.suffix != ".md":
            continue
        seen.add(p)
        if p not in wanted:
            continue  # a link target only
        for link in links_of(p):
            if not is_external(link):
                todo.append(resolve(p, link)[0])
    missing = sorted(str(p.relative_to(REPO)) for p in wanted - seen)
    assert not missing, f"not reachable from docs/README.md: {missing}"


# An e-mail address, somebody's home directory, an address on a private network. A position can't be told from an example
# by a pattern: docs/STYLE.md rule 4 has the example station to use.
PERSONAL = re.compile(r"[\w.+-]+@[\w-]+\.(?:com|net|org|io|dev|me)\b|[A-Z]:[\\/]Users[\\/](?![<%])\w+|/home/(?!pi/|<)\w+"
                      r"|\b(?:10|192\.168|100\.(?:6[4-9]|[7-9]\d|1[01]\d|12[0-7]))(?:\.\d{1,3}){2,3}\b", re.I)


@pytest.mark.parametrize("page", pages(), ids=lambda p: str(p.relative_to(REPO)).replace("\\", "/"))
def test_no_personal_details(page):
    hits = [ln.strip()[:100] for ln in page.read_text(encoding="utf-8").splitlines() if PERSONAL.search(ln)]
    assert not hits, f"personal details in {page.relative_to(REPO)} (docs/STYLE.md rule 4): {hits}"


def docs_pages() -> list[Path]:
    """The pages under docs/: what a documentation site renders (the READMEs by the code stay on the code host)."""
    return [p for p in pages() if DOCS in p.parents]


def nav() -> dict:
    return json.loads((DOCS / "nav.json").read_text(encoding="utf-8"))


def nav_pages() -> list[str]:
    n = nav()
    out = [n["home"]]
    for section in n["sections"]:
        out += ([section["index"]] if "index" in section else []) + section["pages"]
    return out


def test_the_site_navigation_lists_every_page_once():
    """docs/nav.json is the order a documentation site shows the pages in (docs/STYLE.md "On the web")."""
    listed = nav_pages()
    twice = sorted({p for p in listed if listed.count(p) > 1})
    assert not twice, f"docs/nav.json lists a page more than once: {twice}"
    have = {p.relative_to(DOCS).as_posix() for p in docs_pages()}
    assert not sorted(set(listed) - have), f"docs/nav.json lists pages that don't exist: {sorted(set(listed) - have)}"
    assert not sorted(have - set(listed)), f"pages missing from docs/nav.json: {sorted(have - set(listed))}"
    assert all(s["title"] and s["pages"] for s in nav()["sections"])
    stray = sorted(set(nav().get("labels", {})) - set(listed))
    assert not stray, f"docs/nav.json has labels for pages it doesn't list: {stray}"
    url = nav()["repository"]["url"]
    assert re.fullmatch(r"https://github\.com/[\w.-]+/[\w.-]+", url), "repository.url: the GitHub address"


@pytest.mark.parametrize("page", docs_pages(), ids=lambda p: str(p.relative_to(REPO)).replace("\\", "/"))
def test_every_page_opens_with_a_title_and_a_summary(page):
    """A site takes a page's title from its first heading and its description from the sentence under it."""
    lines = [ln for ln in page.read_text(encoding="utf-8").splitlines() if ln.strip()]
    assert re.match(r"# \S", lines[0]), f"{page.relative_to(REPO)} doesn't start with an H1"
    assert re.match(r"[A-Za-z`*\[(]", lines[1]) and not lines[1].startswith(("* ", "**Status")), \
        f"{page.relative_to(REPO)}: the line under the title isn't a summary sentence: {lines[1][:60]!r}"


def _need(page: str) -> str:
    p = DOCS / page
    if not p.exists():
        pytest.fail(f"docs/{page} does not exist yet")
    return p.read_text(encoding="utf-8")


def test_every_register_is_documented():
    text = _need("firmware/registers.md")
    defines = re.findall(r"#define PR_(\w+) (0x[0-9A-Fa-f]+)", (REPO / "firmware/gnss/proto.h").read_text(encoding="utf-8"))
    assert len(defines) > 50
    missing = [f"{a} {n}" for n, a in defines
               if not (re.search(rf"\b{n}\b", text) and re.search(rf"\b{a}\b", text, re.I))]
    assert not missing, f"registers missing from docs/firmware/registers.md: {missing}"


def test_every_pglns_sentence_is_documented():
    # the receiver firmware and the position engine it links (firmware/lib/engine: Q / R / O / U)
    srcs = [*(REPO / "firmware/gnss").glob("*.c"), *(REPO / "firmware/lib/engine").glob("*.c")]
    src = "".join(p.read_text(encoding="utf-8") for p in srcs)
    sentences = set(re.findall(r"\$PGLNS,([A-Z])\b", src))
    assert len(sentences) >= 8
    text = _need("firmware/nmea.md")
    missing = sorted(s for s in sentences if f"$PGLNS,{s}" not in text)
    assert not missing, f"$PGLNS sentences missing from docs/firmware/nmea.md: {missing}"


def test_every_option_is_documented():
    options = re.findall(r"^#ifndef (GNSS_\w+)", (REPO / "firmware/gnss/gnss_cfg.h").read_text(encoding="utf-8"), re.M)
    assert len(options) > 10
    text = _need("firmware/configuration.md")
    missing = sorted({o for o in options if o not in text})
    assert not missing, f"options missing from docs/firmware/configuration.md: {missing}"


def test_every_rtl_file_is_documented():
    p = REPO / "gateware/rtl/README.md"
    assert p.exists(), "gateware/rtl/README.md does not exist yet"
    text = p.read_text(encoding="utf-8")
    missing = [f.name for f in (REPO / "gateware/rtl").iterdir()
               if f.suffix in (".v", ".vh") and f.name not in text]
    assert not missing, f"RTL files missing from gateware/rtl/README.md: {missing}"


def test_every_tool_is_documented():
    text = _need("software/tools.md")
    missing = [f.name for f in (REPO / "scripts").glob("*.py") if f.name not in text]
    assert not missing, f"scripts missing from docs/software/tools.md: {missing}"


def test_every_python_module_is_documented():
    p = REPO / "glonass/README.md"
    assert p.exists(), "glonass/README.md does not exist yet"
    text = p.read_text(encoding="utf-8")
    missing = [f.name for f in (REPO / "glonass").glob("*.py") if f.name != "__init__.py" and f.name not in text]
    assert not missing, f"modules missing from glonass/README.md: {missing}"


def test_every_ball_on_the_carrier_page_exists_in_its_constraints():
    text = _need("hardware/carrier.md")
    lpf = (REPO / "gateware/boards/carrier.lpf").read_text(encoding="utf-8")
    sites = set(re.findall(r'LOCATE COMP "[^"]+"\s+SITE "(\w+)"', lpf))
    assert sites
    # D5 and E5 are the test points, TP6 and TP7: glonass/boards.py, in soc.py's platform and not in this constraint file
    missing = sorted(set(re.findall(r"`([A-Z]\d{1,2})`", text)) - sites - {"D5", "E5"})
    assert not missing, f"balls on docs/hardware/carrier.md not in carrier.lpf: {missing}"


COMMAND = re.compile(r"((?:scripts|examples|gateware/litex|gateware)/[\w/]+\.py)([^\n|#]*)")


@pytest.mark.parametrize("page", pages(), ids=lambda p: str(p.relative_to(REPO)).replace("\\", "/"))
def test_documented_commands_use_real_options(page):
    """Every --flag after a documented script exists in that script: a command that can't work is worse than none."""
    text = page.read_text(encoding="utf-8")
    bad = []
    for block in FENCE.finditer(text):
        for script, rest in COMMAND.findall(block.group(0)):
            path = REPO / script
            if not path.exists():
                bad.append(f"{script}: no such script")
                continue
            source = path.read_text(encoding="utf-8", errors="replace")
            bad += [f"{script} {flag}" for flag in re.findall(r"(?<![\w-])--[a-z][\w-]*", rest)
                    if flag != "--help" and flag not in source]
        # a bare "python" may be the LiteX environment, which has no numpy: docs/STYLE.md
        bad += re.findall(r"(?m)^\s*python (?:scripts|examples|firmware)/\S+", block.group(0))
    assert not bad, f"commands in {page.relative_to(REPO)} use options that don't exist: {bad}"
