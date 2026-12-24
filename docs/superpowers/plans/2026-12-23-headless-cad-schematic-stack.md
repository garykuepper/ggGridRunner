# Headless CAD, Electrical Schematic & Wiring Stack Setup Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Install and verify a headless Linux (`encom`, Ubuntu 26.04.1 LTS) mechanical CAD, electrical schematic, and wiring harness stack (`Build123d` as local offline complement to Onshape + Onshape Labs MCP, `KiCad 9 CLI`, and `WireViz`) paired cleanly with the existing self-hosted `draw.io` MCP server, wired into `GridRunner`'s parametric `simulation/rover_geometry.py` and `docs/pinouts.md`.

**Architecture:** Keep **Onshape** (plus Onshape Labs FeatureScript/Metadata MCP and REST API) as the primary collaborative mechanical CAD source of truth, backed by local `Build123d` (isolated Python 3.12 `uv` environment in `cad/`) importing `simulation/rover_geometry.py` for unlimited offline B-rep clearance/print-envelope checks and STEP/STL/SVG/DXF exports without burning Onshape Free-plan API quota. `KiCad 9` (`kicad-cli`, native Ubuntu 26.04 package) owns schematics, ERC, BOM, and PCB 3D STEP exports (imported straight into Onshape/Build123d) under `hardware/kicad/`; `WireViz` (`uv tool`) renders pin-to-pin wiring harnesses under `hardware/wiring/`; and the existing `drawio` MCP server (`http://172.17.0.1:3070/mcp`) stays focused on high-level block diagrams, power trees, and documentation.

**Tech Stack:** Ubuntu 26.04.1 LTS (`encom`), `uv` + CPython `3.12`, `build123d` (OpenCASCADE / `cadquery-ocp`), `pytest`, `wireviz` + Graphviz (`/usr/bin/dot`), `kicad` `9.0.8+dfsg-1` (`kicad-cli`, `kicad-symbols`, `kicad-footprints`), self-hosted `drawio` MCP.

**Spec:** Scoped interactively on 2026-12-23 against `/home/flynn/SkyGrid/GridRunner/docs/superpowers/specs/2026-09-24-chassis-corner-layout-design.md`, `/home/flynn/SkyGrid/GridRunner/simulation/rover_geometry.py`, and `/home/flynn/SkyGrid/GridRunner/docs/pinouts.md`.

## Global Constraints

- Host OS: Ubuntu 26.04.1 LTS (`encom`, x86_64), headless (all verification commands must pass with `DISPLAY=""`).
- `build123d` and `wireviz` MUST use CPython `3.12` (via `uv` — `/home/flynn/.local/bin/python3.12`), NOT the system `3.14.4` interpreter, so `cadquery-ocp` binary wheels install cleanly with zero source compilation.
- `kicad` (`9.0.8+dfsg-1`), `kicad-symbols`, and `kicad-footprints` come directly from Ubuntu 26.04 `resolute/universe` (`apt-get install --no-install-recommends`) — no third-party PPA required.
- Sudo installation (Task 3) MUST obtain credentials via `request_secret` (`delivery: "file"`) and run `sudo -S -p '' ... < "$file"` — never ask for a password in chat.
- Generated heavy artifacts (`cad/.venv/`, `cad/out/`, `hardware/wiring/out/`, KiCad `*-backups/` and `fp-info-cache`) MUST be git-ignored; only text sources (`.py`, `.toml`, `.yml`, `.kicad_pro`, `.kicad_sch`, `.md`) are tracked in Git.
- Do not commit or push changes until Gary explicitly confirms.

## Review Focus

- **Python 3.14 ABI wheel failure on `cadquery-ocp` / headless OpenCASCADE crash** — `cad/` MUST pin `requires-python = ">=3.12,<3.13"` (or `uv --python 3.12`) and verify `DISPLAY=""` B-rep solid boolean, `is_valid`, and STEP/STL/DXF/SVG export (pinned in Task 1, Steps 1–4).
- **Oversized or invalid printable geometry slipping past CAD export** — automated `pytest` assertions MUST fail if a part exceeds `rover_geometry.ENV` (`140.0 mm`) or produces an invalid/zero-volume solid (pinned in Task 1, Step 1).
- **Wiring harness YAML drifting from `docs/pinouts.md`** — `hardware/wiring/controller_harness.yml` MUST match exact validated controller nets (`D0/RX1 ← XBee DOUT`, `D1/TX1 → XBee DIN`, `D2/SDA`, `D3/SCL`, 2× 4.7 kΩ pull-ups, 5 V/GND) and render cleanly via `DISPLAY="" wireviz` using `/usr/bin/dot` (pinned in Task 2, Steps 1–3).
- **Headless `kicad-cli` Qt/X11 or missing symbol-library failure** — `DISPLAY="" kicad-cli sch erc --exit-code-violations`, `sch export svg`, and `sch export bom` MUST exit `0` with zero X11 errors on the smoke-test schematic (pinned in Task 3, Steps 2–4).
- **Binary/venv clutter leaking into `git status`** — `.gitignore` rules MUST exclude `cad/.venv/`, `cad/out/`, `hardware/wiring/out/`, and KiCad backup/cache artifacts, verified via `git status --short` after running all exporters (pinned in Task 1, Step 3 & Task 4, Step 3).

---

### Task 1: Headless `Build123d` Python 3.12 Environment (`cad/`) + `rover_geometry.py` Pipeline Test

**Files:**
- Modify: `.gitignore`
- Create: `cad/pyproject.toml`
- Create: `cad/export_kingpin_block.py`
- Create: `cad/tests/test_cad_pipeline.py`

**Interfaces:**
- Consumes: `simulation/rover_geometry.py` (`BLOCK`, `ENV`)
- Produces:
  - `cad/.venv/` (git-ignored CPython 3.12 venv with `build123d`, `numpy`, `pytest`)
  - `cad/export_kingpin_block.py`:
    - `build_kingpin_block(edge_mm: float = BLOCK, bore_d_mm: float = 3.2) -> Part` (cube of `edge_mm` with orthogonal horizontal fore-aft pin bore along Y and vertical kingpin bore along Z, filleted exterior edges)
    - `check_print_envelope(part: Part, max_mm: float = ENV) -> tuple[float, float, float]` (raises `ValueError` if any bounding-box axis exceeds `max_mm` or `!part.is_valid`)
    - `export_part_artifacts(part: Part, out_dir: Path, stem: str) -> dict[str, Path]` (writes `<stem>.step`, `<stem>.stl`, `<stem>.svg`, `<stem>.dxf` and returns their paths)

- [ ] **Step 1: Add `.gitignore` entries and create `cad/pyproject.toml` pinned to Python 3.12**

Append ignore rules to `.gitignore` for `cad/.venv/`, `cad/out/`, `hardware/wiring/out/`, `hardware/kicad/**/out/`, `*-backups/`, and `fp-info-cache`.
Create `cad/pyproject.toml` declaring `requires-python = ">=3.12,<3.13"` and dependencies `build123d`, `numpy`, `pytest`.

- [ ] **Step 2: Provision `cad/.venv` with `uv` and write failing test `cad/tests/test_cad_pipeline.py`**

Run:
```bash
uv venv --python 3.12 cad/.venv
uv pip install --python cad/.venv/bin/python build123d numpy pytest
```
Expected: Exit `0`; binary `cadquery-ocp` wheel installs cleanly with zero C++ compilation.

Create `cad/tests/test_cad_pipeline.py` asserting (Review Focus #1 & #2):
1. `build_kingpin_block()` returns a valid solid (`part.is_valid`), `0 < part.volume < BLOCK**3`, and `check_print_envelope(part)` returns `(10.0, 10.0, 10.0)` within `1e-3` mm.
2. `check_print_envelope(build_kingpin_block(edge_mm=ENV + 5.0))` raises `ValueError` (proves envelope gate catches oversized parts).
3. `export_part_artifacts(part, tmp_path, "kingpin_block")` creates non-empty `.step`, `.stl`, `.svg`, and `.dxf` files under `DISPLAY=""`.

Run: `DISPLAY="" cad/.venv/bin/pytest cad/tests/test_cad_pipeline.py -v`
Expected: FAIL (`ModuleNotFoundError: No module named 'export_kingpin_block'`).

- [ ] **Step 3: Implement `cad/export_kingpin_block.py`**

Implement `build_kingpin_block`, `check_print_envelope`, `export_part_artifacts` (using `export_step`, `export_stl`, `ExportSVG`, `ExportDXF` from `build123d`), plus a `if __name__ == "__main__":` CLI entrypoint that exports to `cad/out/`.

- [ ] **Step 4: Run headless `pytest` and CLI export smoke test**

Run:
```bash
DISPLAY="" PYTHONPATH=cad:simulation cad/.venv/bin/pytest cad/tests/test_cad_pipeline.py -v
DISPLAY="" PYTHONPATH=cad:simulation cad/.venv/bin/python cad/export_kingpin_block.py
ls -lh cad/out/
git status --short cad/
```
Expected: All pytest tests PASS; `cad/out/kingpin_block.{step,stl,svg,dxf}` exist and are non-empty; `git status --short cad/` shows zero untracked files under `cad/.venv/` or `cad/out/`.

---

### Task 2: Headless `WireViz` Install + Validated Controller Wiring Harness (`hardware/wiring/`)

**Files:**
- Create: `hardware/wiring/controller_harness.yml`

**Interfaces:**
- Consumes: `/usr/bin/dot` (Graphviz, already installed), `docs/pinouts.md` controller wiring
- Produces: `~/.local/bin/wireviz` CLI + `hardware/wiring/controller_harness.yml` (renders SVG, PNG, HTML BOM into `hardware/wiring/out/`)

- [ ] **Step 1: Install `wireviz` via `uv tool`**

Run:
```bash
uv tool install --python 3.12 wireviz
DISPLAY="" wireviz --version
```
Expected: Exit `0`; prints installed `WireViz` version cleanly from `~/.local/bin/wireviz`.

- [ ] **Step 2: Author `hardware/wiring/controller_harness.yml` matching `docs/pinouts.md`**

Create `hardware/wiring/controller_harness.yml` defining connectors (`ProMicro_5V`, `Hobbytronics_PS4BT_0x29`, `OLED_SSD1306_0x3C`, `XBee_S2C_Explorer`, `I2C_Pullups_4k7`), color-coded cables/bundles, and exact pin-to-pin connections (`D1/TX1 -> XBee DIN`, `D0/RX1 <- XBee DOUT`, `D2/SDA` + `D3/SCL` shared to Hobbytronics, OLED, and 4.7 kΩ pull-ups to 5 V, plus optional dashed/noted `D4 -> Hobbytronics RST`, and 5 V / GND power distribution).

- [ ] **Step 3: Render harness headlessly and verify outputs (Review Focus #3)**

Run:
```bash
mkdir -p hardware/wiring/out
DISPLAY="" wireviz -o hardware/wiring/out/controller_harness hardware/wiring/controller_harness.yml
ls -lh hardware/wiring/out/
```
Expected: Exit `0`; `controller_harness.svg`, `controller_harness.png`, and `controller_harness.bom.tsv` generated and non-empty.

---

### Task 3: Headless `KiCad 9` (`kicad-cli`) Install + ERC/BOM/SVG Smoke Test (`hardware/kicad/`)

**Files:**
- Create: `hardware/kicad/smoke-test/smoke-test.kicad_pro`
- Create: `hardware/kicad/smoke-test/smoke-test.kicad_sch`

**Interfaces:**
- Consumes: Ubuntu 26.04 `resolute/universe` (`kicad 9.0.8+dfsg-1`, `kicad-symbols`, `kicad-footprints`), `request_secret` sudo file
- Produces: `/usr/bin/kicad-cli` (`9.0.8`), verified headless ERC / SVG / BOM pipeline

- [ ] **Step 1: Request sudo secret (if needed) and install KiCad 9 headlessly**

Use `request_secret` (`delivery: "file"`) to obtain the sudo password, then run:
```bash
sudo -S -p '' apt-get update < "$SECRET_FILE" && \
sudo -S -p '' DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends kicad kicad-symbols kicad-footprints < "$SECRET_FILE"
DISPLAY="" kicad-cli --version
```
Expected: Exit `0`; prints `9.0.8` (or `9.0.x`).

- [ ] **Step 2: Create minimal KiCad 9 smoke-test schematic `hardware/kicad/smoke-test/`**

Create `hardware/kicad/smoke-test/smoke-test.kicad_pro` and `hardware/kicad/smoke-test/smoke-test.kicad_sch` (valid KiCad 9 S-expression schematic containing a simple verified power-flag + resistor circuit or clean empty valid sheet with title block) so `kicad-cli sch erc` exercises the real KiCad 9 schematic parser and ERC engine.

- [ ] **Step 3: Run headless `kicad-cli` ERC, SVG, and BOM exports (Review Focus #4)**

Run:
```bash
mkdir -p hardware/kicad/smoke-test/out
DISPLAY="" kicad-cli sch erc --exit-code-violations -o hardware/kicad/smoke-test/out/erc.rpt hardware/kicad/smoke-test/smoke-test.kicad_sch
DISPLAY="" kicad-cli sch export svg -o hardware/kicad/smoke-test/out hardware/kicad/smoke-test/smoke-test.kicad_sch
DISPLAY="" kicad-cli sch export bom -o hardware/kicad/smoke-test/out/bom.csv hardware/kicad/smoke-test/smoke-test.kicad_sch
ls -lh hardware/kicad/smoke-test/out/
```
Expected: All three commands exit `0` under `DISPLAY=""` with zero ERC violations and non-empty `erc.rpt`, `.svg`, and `bom.csv`.

---

### Task 4: Workflow Documentation (`docs/cad-workflow.md` + `AGENTS.md`) & End-to-End Verification

**Files:**
- Create: `docs/cad-workflow.md`
- Modify: `AGENTS.md`

**Interfaces:**
- Consumes: Commands verified in Tasks 1–3 + existing `drawio` MCP (`http://172.17.0.1:3070/mcp`)
- Produces: Single reference doc for agents and Gary covering the 4-layer split (`rover_geometry.py` → `Build123d`, `KiCad 9 CLI`, `WireViz`, `draw.io MCP`) and exact verification commands.

- [ ] **Step 1: Write `docs/cad-workflow.md` and link it from `AGENTS.md`**

Document:
1. Tool ownership table (Onshape + Onshape Labs MCP as primary mechanical CAD, local `Build123d` for offline/unlimited 3D sweeps & STEP/STL/DXF/SVG exports, `KiCad 9 CLI` for schematics/ERC/BOM/PCB STEP into Onshape, `WireViz` for harnesses, `draw.io MCP` for system/logical diagrams).
2. Onshape Labs MCP opt-in & OAuth setup notes (`https://fs-mcp.labs.onshape.app/mcp`, Free-plan ~2,500 API calls/year & public-docs caveats).
3. Exact headless commands on `encom` (including `DISPLAY=""` and `PYTHONPATH=cad:simulation`).
4. Single-source-of-truth rules (no hand-redrawing parametric geometry in draw.io; commit text sources only, never `.stl`/`.step`/`.venv`).
5. Add a one-line reference in `AGENTS.md` pointing to `docs/cad-workflow.md`.

- [ ] **Step 2: Run full end-to-end headless verification across all installed tools (Review Focus #5)**

Run:
```bash
DISPLAY="" PYTHONPATH=cad:simulation cad/.venv/bin/pytest cad/tests/test_cad_pipeline.py -v && \
DISPLAY="" wireviz -o hardware/wiring/out/controller_harness hardware/wiring/controller_harness.yml && \
DISPLAY="" kicad-cli sch erc --exit-code-violations -o hardware/kicad/smoke-test/out/erc.rpt hardware/kicad/smoke-test/smoke-test.kicad_sch && \
git status --short
```
Expected: All three toolchains exit `0` headlessly, and `git status --short` shows only clean text source/doc files (zero `.venv`, `.stl`, `.step`, `.svg`, `.png`, or KiCad backup clutter).
