# GridRunner Headless CAD, Electrical Schematic & Diagram Workflow

Single reference for dividing mechanical CAD, electrical schematics, wiring harnesses, and system diagrams across **Onshape**, local headless tools on `encom`, and the self-hosted **draw.io MCP** server.

## 1. Tool Ownership (Single Source of Truth)

| Layer | Primary Tool | Location / Runtime | Owns |
| :--- | :--- | :--- | :--- |
| **Collaborative Mechanical CAD** | **Onshape** + Onshape Labs MCP + REST API | Cloud (`cad.onshape.com`), `simulation/test_onshape_api.py` | Master 3D assemblies, interactive modeling, FeatureScript custom features, drawings, PDM |
| **Offline Parametric 3D/2D CAD** | **`Build123d` 0.15** (Python 3.12 `uv` venv) | `cad/` (`cad/.venv`, imports `simulation/rover_geometry.py`) | Unlimited offline B-rep clearance & `140 mm` print-envelope checks, STEP/STL/SVG/DXF exports without consuming Onshape API quota |
| **Electrical Schematics & PCBs** | **`KiCad 9 CLI`** (`kicad/kicad:9.0` Docker, pinned `9.0.9`) | `hardware/kicad/` via `scripts/kicad-cli` (symlinked at `~/.local/bin/kicad-cli`) | Schematics, headless ERC, BOM CSV, SVG/PDF plots, 3D PCB `.step` exports into Onshape/Build123d |
| **Off-Board Wiring Harnesses** | **`WireViz` 0.4** (`uv tool` + Graphviz `dot`) | `hardware/wiring/` via `~/.local/bin/wireviz` | Pin-to-pin cable/harness diagrams and harness BOMs matching `docs/pinouts.md` |
| **System & Logical Diagrams** | **draw.io MCP** (self-hosted on `encom`) | `http://172.17.0.1:3070/mcp` (via `mcp-gateway`) | Subsystem block diagrams, power/ground trees, state machines, high-level routing overlays |

## 2. Exact Headless Commands (`encom`)

All commands run headlessly (`DISPLAY=""`) with zero X11 dependency.

### Build123d (Mechanical CAD — Python 3.12)

Provisioning (already done on `encom`; Python 3.12 avoids 3.14 ABI wheel lag):

```bash
uv venv --python 3.12 cad/.venv
uv pip install --python cad/.venv/bin/python build123d numpy pytest
```

Test and export (`cad/out/` is git-ignored):

```bash
DISPLAY="" PYTHONPATH=cad:simulation cad/.venv/bin/pytest -W error cad/tests/test_cad_pipeline.py -v
DISPLAY="" PYTHONPATH=cad:simulation cad/.venv/bin/python cad/export_kingpin_block.py
```

### WireViz (Wiring Harnesses)

Installed via `uv tool install --python 3.12 wireviz` (uses `/usr/bin/dot`):

```bash
mkdir -p hardware/wiring/out
DISPLAY="" wireviz -o hardware/wiring/out hardware/wiring/controller_harness.yml
```

*Watch-out:* WireViz injects `notes` directly into Graphviz HTML labels — avoid raw `<`, `>`, or `&` characters in `notes` strings.

### KiCad 9 CLI (Dockerized `kicad/kicad:9.0.9`)

Tracked in [scripts/kicad-cli](../scripts/kicad-cli) and symlinked at `~/.local/bin/kicad-cli`. It runs `docker run --rm --user $(id -u):$(id -g) -e HOME=/tmp -e XDG_CONFIG_HOME=/home/kicad/.config -e XDG_CACHE_HOME=/tmp/.cache` against the pinned `kicad/kicad@sha256:e638b79b...` (`9.0.9`) image, bind-mounting only the enclosing Git repo root (or `$PWD`), so standard KiCad 9 `sym-lib-table`/`fp-lib-table` libraries resolve cleanly without exposing `$HOME` or creating root-owned outputs:

```bash
mkdir -p hardware/kicad/smoke-test/out
DISPLAY="" kicad-cli sch erc --exit-code-violations \
  -o hardware/kicad/smoke-test/out/erc.rpt \
  hardware/kicad/smoke-test/smoke-test.kicad_sch
DISPLAY="" kicad-cli sch export svg \
  -o hardware/kicad/smoke-test/out \
  hardware/kicad/smoke-test/smoke-test.kicad_sch
DISPLAY="" kicad-cli sch export bom \
  -o hardware/kicad/smoke-test/out/bom.csv \
  hardware/kicad/smoke-test/smoke-test.kicad_sch
```

*(Note: `sch erc` verifies `Device:R` against the container's external `/home/kicad/.config/kicad/9.0/sym-lib-table` and `/usr/share/kicad/symbols/Device.kicad_sym` — a broken library config fails ERC with `lib_symbol_issues`.)*

For future PCB 3D export straight into Onshape / Build123d *(not yet smoke-tested until the first `.kicad_pcb` board file exists)*:

```bash
DISPLAY="" kicad-cli pcb export step --subst-models -o out/board.step board.kicad_pcb
```

## 3. Onshape Labs MCP Setup & Caveats

- **Subscribe & OAuth (browser step):** Opt into Onshape Labs in the Onshape App Store and subscribe to **FeatureScript MCP** (`https://fs-mcp.labs.onshape.app/mcp`) and **Metadata MCP** (plus **Import/Export MCP** as available). Connect from your MCP client over HTTP transport and complete OAuth sign-in.
- **Free-plan limits:** MCP tool calls count against Onshape's REST API quota (~2,500 calls/year on Free/Standard), and documents created on a Free plan are public. Keep high-iteration geometry/clearance sweeps local in `simulation/` + `cad/`, and use Onshape MCP for deliberate FeatureScript features and live document updates.

## 4. Source-of-Truth & Git Hygiene Rules

- **Never hand-redraw true-scale geometry or pin-level netlists in draw.io.** Keep parametric dimensions in `simulation/rover_geometry.py` / Onshape and electrical connectivity in `hardware/kicad/` + `hardware/wiring/`.
- **Avoid pixel-drifting annotations:** Only overlay CAD-exported SVGs in draw.io for frozen milestones, not during active geometry iteration.
- **Commit text sources only:** Track `.py`, `.toml`, `.yml`, `.kicad_pro`, `.kicad_sch`, `.kicad_pcb`, and `.drawio` XML. Keep `cad/.venv/`, `cad/out/`, `hardware/wiring/out/`, `hardware/kicad/**/out/`, `*-backups/`, and `fp-info-cache` git-ignored.
