# Documentation style guide

How the pages in this documentation are written, so they read like one set of docs. The model is the
Arduino and Raspberry Pi documentation: start from what the reader wants to do, show real output, and
keep the deep detail one link away.

## Who it is for

Someone comfortable with an Arduino or a Raspberry Pi, a soldering iron and a terminal, who has never
written Verilog and doesn't know how satellite navigation works. Explain the first use of a term, or
link it to the [glossary](glossary.md).

## Where things go

```
docs/
  README.md             the landing page: what this is, where to go next
  nav.json              the order of the pages on a documentation site ("On the web", below)
  how-it-works.md       the idea: GLONASS, and the path from antenna to position
  STATUS.md             what is verified on hardware, what is simulated, what is open
  faq.md                short answers, each with a link to the page that has the detail
  glossary.md           every term and abbreviation
  troubleshooting.md    symptom -> cause -> fix
  getting-started/      from nothing to a first result
  guides/               one task each: goal, steps, result
  hardware/             a product page per board, wiring, pinouts
  fpga/                 what is in the FPGA, how to build and simulate it
  firmware/             how the receiver software works, its options, its output
  software/             the PC and Pi tools, the Python reference receiver
  testing/              how everything is tested, how to add a test
  reference/            detailed specifications
```

The capitalised pages directly in `docs/` (`CARRIER_BRINGUP.md`, `MCU_LINK.md` and others) are the detailed documents.
Source code and tests cite them by path, so they stay where they are. Other pages summarise them and link to them as
"Full detail". File names of new pages are lowercase with hyphens.

## Page types

Every page starts with an H1 and a one-sentence summary of what it is for, and ends with a **Next** or
**See also** section. Keep a page under about 200 lines; split it if it grows past that.

**Product page** (one board): a **Status** line under the summary, a picture (say when it is a render and not a
photograph), then *Overview*, *Tech specs* (a table), connectors and pinout (a diagram, then tables), *Power*, how to
use or program it, *Known issues* (what was seen on a board, as plain warnings, with *Not yet tested* after it) or
*Known limits* (for a board that hasn't run yet: what the design leaves open), *Design files* (a table: the schematic PDF, the KiCad project, the manufacturing files, the order notes, and the line
naming what the page was checked against), *Next*.

**Getting started** and **guide**: the goal in a sentence, *You'll need*, numbered steps with the exact
command, *You should see* with real output after any step that can go wrong, *What's happening* (short),
*If it doesn't work*, *Next*.

**Concept page**: the idea in plain language first, then the detail, with a diagram.

**Reference page**: tables first, prose only where a table can't say it, and a closing *Source of truth*
line naming the files the page was checked against.

## Rules

1. **Check every fact against the code.** Every pin, register, default, number and command comes from the
   source named in *Source of truth*. Where an older document and the code disagree, the code wins (and the
   disagreement gets reported, not copied). If you can't verify something, leave it out or say it is
   unverified.
2. **Show real output only.** Run the command, or use output captured from the receiver. Never write what
   the output "should" look like from memory.
3. **Be honest about status.** Where it matters, say which of these applies, in these words:
   **Verified on hardware** (seen on the first carrier board: say what was seen, and link to the step of
   [CARRIER_BRINGUP.md](CARRIER_BRINGUP.md) that records it), **Simulation only** (it works in simulation or on a
   model, and hasn't run on a board), **Not yet tested** (designed, perhaps built, but not powered, measured or
   tried). A simulation result stays **Simulation only** even when the board works. All hardware evidence comes from
   one board, so say "on the first board", not "on the carrier". Where only "an earlier development board" has shown
   something, use those words, sparingly, and don't describe that board. [Status](STATUS.md) is the one place that
   lists what is verified: other pages state their own status in a line and link to it.
4. **No personal details.** No precise location of the receiver, host names, network addresses or email
   addresses. Example positions come from the test scenario (Wettzell, Germany). Write `<pi-host>` for the
   Raspberry Pi. `tests/test_docs.py` catches what a pattern can catch; positions are up to you.
5. **No project history.** Say what is true now, not how it got that way. A hazard learned the hard way goes in as a
   plain warning.
6. **Don't duplicate; link.** A table of 200 registers lives in one place. Summarise and link everywhere else.

## Formatting

* Commands in fenced `bash` blocks, one per line, run from the repository root. Python is
  `.venv/Scripts/python` (Windows venv, the development setup); mention `.venv/bin/python` once per page
  where it matters.
* Callouts are blockquotes that start with a bold word:
  `> **Note:**` for useful context, `> **Tip:**` for a shortcut, and `> **Warning:**` for anything that can
  damage hardware, lose data or leave the board unreachable.
* Links are relative. Link to source files too: `[proto.h](../../firmware/gnss/proto.h)`.
* Numbers carry units. Frequency channels are written k = +3, ball names as `T3`, registers as `0x5F PPS_STATE`.
* Diagrams that matter are SVG files in `docs/img/` with a solid white background so they read in dark mode,
  and text as real text. Check a diagram by rendering it. Small sketches can be ASCII in a fenced block.
* Say "you" and use the imperative. Short sentences. Avoid "simply" and "just".

## On the web

The same Markdown files are the pages of the project's website, so write them to work in both places.

* [nav.json](nav.json) lists the public pages under `docs/` in the order a site shows them: sections, each with an
  optional index page. A new page goes into it, once. `labels` gives a page a shorter name for the sidebar where its
  title is long. `repository.url` is the public address of the repository.
* A site takes a page's **title** from its H1 and its **description** from the sentence under it, so every page starts
  with both, before any status line, callout or picture.
* A relative link to another page under `docs/` becomes a link to that page on the site. A relative link that leaves
  `docs/` (a source file, a folder under `hardware/`, a README next to the code) becomes a link to that file in the
  repository. Write both as plain relative links, as now.
* Pictures are relative links too. They may live outside `docs/img/` when another part of the tree makes them (the
  antenna's renders, for example): don't copy a generated picture.
* Callouts are the three blockquote forms under *Formatting*. A site may draw them as coloured boxes, and it finds
  them by the bold first word.
* No raw HTML, and no front matter: the files have to read well on the code host as they are.

## Keeping it true

`tests/test_docs.py` runs in the default test tier. It checks that:

* every relative link and image resolves, including `#anchors`;
* every page can be reached from `docs/README.md`, and is in `nav.json` exactly once;
* every page starts with a title and a summary sentence;
* every register in `proto.h`, every `$PGLNS` sentence, every overridable option in `gnss_cfg.h`, every
  RTL file and every host tool is documented;
* every option in a documented command exists in that script, and no command uses a bare `python` for a project tool;
* no page contains an e-mail address, a home directory or an address on a private network.

When you add a register, a sentence, an option, a Verilog file or a script, the test tells you which page
to update.

## See also

* [Documentation home](README.md)
