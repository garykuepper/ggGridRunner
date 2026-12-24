# GridRunner Embedded Rust Research & Corpus Intake Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Ingest the 5 GridRunner hardware datasheets and 4 official open-access Rust/embedded-Rust books directly into `/home/flynn/gg-library`, index them for search, queue 3 overnight DeepThought `deep` research jobs covering STM32F103 Rust firmware design, and synthesize the verified findings into `GridRunner/docs/research/`.

**Architecture:** Manual reference intake runs first (offline/deterministic download + Pandoc EPUB build → `research library import --dry-run` → `--apply` → optional spend-gated Google vector indexing) so the local corpus is ready and `catalog.sqlite` is lock-free before DeepThought's overnight `research` queue runs. All source binaries stay in `/home/flynn/gg-library` (staging in `~/tmp/gridrunner-rust-intake/`); only verified Markdown annotations citing `library_id` land in the `GridRunner` Git repo.

**Tech Stack:** `curl`, `pdfinfo` (Poppler), `git`, Python 3, `pandoc` 3.14 (via `capped -m 2G`), `research` CLI (`~/scripts/research`), `gg-library` (`/home/flynn/gg-library`), DeepThought GPT Researcher (`deep` mode).

**Spec:** Scoped interactively on 2026-12-23 against `/home/flynn/SkyGrid/PLAN.md`, `/home/flynn/SkyGrid/GridRunner/docs/hardware.md`, and `/home/flynn/SkyGrid/GridRunner/docs/pinouts.md` (no separate spec file).

## Global Constraints

- **No source files in Git repos:** Keep all downloaded PDFs, cloned book repos, and built EPUBs outside `/home/flynn/SkyGrid/GridRunner` (stage in `~/tmp/gridrunner-rust-intake/`, never `/tmp`; persist only in `/home/flynn/gg-library`).
- **Git boundaries:** Run git only inside `/home/flynn/SkyGrid/GridRunner`; commit and push only when Gary asks.
- **Library write mode:** Use `GG_LIBRARY_ACCESS_MODE=local` for every `research library import` dry-run and apply; keep `RESEARCH_LIBRARY_DIR=/home/flynn/gg-library`.
- **Two-step import:** Always run `research library import --dry-run --manifest <file>` and inspect the manifest before `--apply <file>`. Never overwrite an existing manifest file.
- **One file per `--title`:** `research library import --title` accepts one file at a time; run one manifest per file so every title and subject is explicit.
- **Pandoc execution:** Run Pandoc via `capped -m 2G -- pandoc ...` per `~/DeepThought/AGENTS.md`.
- **Spend & approval gates:** Run strictly read-only dry-runs (`--json` without `--execute`) before any paid `embed-text --execute` or `reindex-visual --execute`. Every paid build requires Gary's explicit approval of the label and `--max-usd` cap (or defer to the standing daily 05:30 `library-embed-update.timer`, $2/mo `auto-YYYY-MM` cap).
- **Lock hygiene:** Finish any `embed-text --execute` / `reindex-visual --execute` run before queuing `research` jobs so embedding batches do not contend on `catalog.lock()` with the source saver.
- **Scope boundary:** Controller firmware (`ATmega32U4` Pro Micro + Hobbytronics PS4BT + SSD1306) stays C++ / PlatformIO and is out of scope for Rust conversion.
- **Markdown style:** GFM tables with `| :--- |` separators and blank lines around fenced code blocks; cite `library_id` and exact source in repo annotations.

## Review Focus

- **HTML error/interstitial saved as `.pdf`:** Vendor servers (ST, TI, SparkFun) occasionally return HTML challenges or 404 pages with HTTP 200; verify `%PDF-` magic bytes and `pdfinfo` page count > 0 on every datasheet before dry-run import (Task 1, Step 2).
- **Unexpanded mdBook `{{#include}}` or AsciiDoc `include::` directives in built EPUBs:** Passing raw book chapters to Pandoc without resolving includes leaves literal `{{#include ...}}` placeholders or drops Embassy's sub-pages; expand all includes in Python and verify zero raw include markers + non-empty spine chapters before import (Task 2, Steps 2–4).
- **Duplicate import, wrong shelf, or `local-only` access drift:** Importing a file already in `gg-library` or omitting `--subject` / `--type` can misfile it into `Unsorted` or fail hosted search; check existing catalog hits first, inspect every dry-run manifest for target shelf + `hosted-permitted`, and verify via `research library find` after apply (Task 1, Steps 3–5; Task 2, Steps 5–7).
- **Unexpected embedding spend on 1,136-page `RM0008` visual pages or catalog lock collision:** Running `reindex-visual --execute` blindly on `RM0008` without reading the dry-run `estimated_usd` could eat the monthly cap or collide with overnight source saving; always inspect `--json` cost first, gate execution on Gary's cap, and run indexing before queuing `research` jobs (Task 3, Steps 1–3).
- **Preflight failure (`exit 9`) or unverified LLM claims in repo docs:** A changed GPT Researcher image fails with exit code 9 instead of queuing, and GPTR citations are not independently verified claims; verify exit code `0` + `research status ID` for all 3 jobs (Task 4, Step 4) and cross-check every STM32 timer/pin and register claim against `RM0008` / `DS5319` / `RM-MPU-9250A-00` in `gg-library` before writing the synthesis (Task 5, Step 2).

---

## File Structure

- Staging workspace (outside Git, deleted in Task 5 after verification):
  - `~/tmp/gridrunner-rust-intake/datasheets/` — 5 verified hardware PDFs
  - `~/tmp/gridrunner-rust-intake/books-src/` — shallow Git clones of the 4 official Rust book repos
  - `~/tmp/gridrunner-rust-intake/books-epub/` — 4 built EPUB3 files
  - `~/tmp/gridrunner-rust-intake/build_rust_epubs.py` — mdBook + AsciiDoc include-expanding EPUB builder
  - `~/tmp/gridrunner-rust-intake/manifests/` — reviewed `research library import` JSON manifests
  - `~/tmp/gridrunner-rust-intake/job_ids.txt` — queued DeepThought job IDs and labels
- Library destination (managed by `research library import`):
  - `/home/flynn/gg-library/Engineering/documents/` — 5 hardware datasheets/manuals
  - `/home/flynn/gg-library/Computer Science & AI/books/` — 4 open-access Rust books
- Repository deliverables (inside `/home/flynn/SkyGrid/GridRunner`):
  - Create: `/home/flynn/SkyGrid/GridRunner/docs/research/2026-12-23-embedded-rust-stm32-synthesis.md`
  - Modify: `/home/flynn/SkyGrid/GridRunner/docs/research/README.md`

---

### Task 1: Download, Verify, and Import the 5 GridRunner Hardware Datasheets

**Files:**
- Stage: `~/tmp/gridrunner-rust-intake/datasheets/*.pdf`
- Manifests: `~/tmp/gridrunner-rust-intake/manifests/datasheet-*.json`
- Target shelf: `/home/flynn/gg-library/Engineering/documents/`

**Interfaces:**
- Consumes: `curl`, `pdfinfo`, `research library import` (`GG_LIBRARY_ACCESS_MODE=local`)
- Produces: 5 admitted `document` records under subject `Engineering` in `/home/flynn/gg-library`, with recorded `sha256` digests in `~/tmp/gridrunner-rust-intake/manifests/imported_datasheets.txt` for Tasks 3 and 5.

| File | Exact Title | Verified Source URL |
| :--- | :--- | :--- |
| `RM0008-STM32F103-Reference-Manual.pdf` | `STM32F101xx, STM32F102xx, STM32F103xx, STM32F105xx and STM32F107xx Advanced ARM-Based 32-Bit MCUs Reference Manual (RM0008)` | `https://www.st.com/resource/en/reference_manual/rm0008-stm32f101xx-stm32f102xx-stm32f103xx-stm32f105xx-and-stm32f107xx-advanced-armbased-32bit-mcus-stmicroelectronics.pdf` |
| `DS5319-STM32F103C8-Datasheet.pdf` | `STM32F103x8 STM32F103xB Medium-Density Performance Line ARM-Based 32-Bit MCU Datasheet (DS5319)` | `https://www.st.com/resource/en/datasheet/stm32f103c8.pdf` |
| `SBOS547-TI-INA226-Datasheet.pdf` | `TI INA226 36V 16-Bit Ultra-Precise I2C Output Current Voltage Power Monitor Datasheet (SBOS547)` | `https://www.ti.com/lit/ds/symlink/ina226.pdf` |
| `PS-MPU-9250A-01-Product-Specification.pdf` | `InvenSense MPU-9250 Nine-Axis MotionTracking Device Product Specification (PS-MPU-9250A-01)` | `https://cdn.sparkfun.com/assets/learn_tutorials/5/5/0/MPU9250REV1.0.pdf` |
| `RM-MPU-9250A-00-Register-Map.pdf` | `InvenSense MPU-9250 Register Map and Descriptions (RM-MPU-9250A-00)` | `https://cdn.sparkfun.com/assets/learn_tutorials/5/5/0/MPU-9250-Register-Map.pdf` |

- [ ] **Step 1: Check for existing duplicates in `gg-library` and download all 5 PDFs**

Run:

```bash
mkdir -p ~/tmp/gridrunner-rust-intake/datasheets ~/tmp/gridrunner-rust-intake/manifests
for q in "RM0008" "STM32F103" "INA226" "MPU-9250"; do
  echo "=== $q ==="
  research library find --type documents -k 3 "$q"
done
```

Expected: Confirm none of the 5 datasheets are already held. Then download each file with `curl -fsSL --retry 2 -o ~/tmp/gridrunner-rust-intake/datasheets/<File> "<Verified Source URL>"`.

- [ ] **Step 2: Verify every PDF is a real, readable PDF (Review Focus #1)**

Run:

```bash
for f in ~/tmp/gridrunner-rust-intake/datasheets/*.pdf; do
  magic=$(head -c 5 "$f")
  pages=$(pdfinfo "$f" | awk '/^Pages:/ {print $2}')
  size=$(stat -c %s "$f")
  echo "$magic | pages=$pages | bytes=$size | $(basename "$f")"
  test "$magic" = "%PDF-" && test "${pages:-0}" -gt 0
done
```

Expected: Exit `0`; every line begins with `%PDF-` and shows `pages>0` (specifically `RM0008` ~1,100+ pages, `DS5319` ~100+ pages, `INA226` ~30+ pages, `MPU-9250` spec & register map ~40–55 pages each). Stop and fix any failed download before proceeding.

- [ ] **Step 3: Generate and inspect one dry-run import manifest per datasheet**

For each of the 5 files, run:

```bash
GG_LIBRARY_ACCESS_MODE=local research library import \
  --dry-run \
  --manifest ~/tmp/gridrunner-rust-intake/manifests/datasheet-<slug>.json \
  --mode copy \
  --type document \
  --subject "Engineering" \
  --title "<Exact Title>" \
  ~/tmp/gridrunner-rust-intake/datasheets/<File>
```

Expected: Exit `0` for all 5; inspect each manifest to verify target shelf is `Engineering/documents`, no duplicate conflict, and access classification is `hosted-permitted` (via `_system/hosted-access-all`).

- [ ] **Step 4: Apply the 5 reviewed manifests and record their SHA-256 digests**

Run for each manifest:

```bash
GG_LIBRARY_ACCESS_MODE=local research library import \
  --apply ~/tmp/gridrunner-rust-intake/manifests/datasheet-<slug>.json
```

Record `<sha256> <File>` into `~/tmp/gridrunner-rust-intake/manifests/imported_datasheets.txt`.
Expected: Exit `0` for all 5 applies.

- [ ] **Step 5: Verify keyword search hits all 5 imported datasheets (Review Focus #3)**

Run:

```bash
for q in "TIM2_CH1 remap RM0008" "STM32F103C8 medium-density" "INA226 shunt voltage register" "MPU-9250 product specification" "MPU-9250 WHO_AM_I register 117"; do
  echo "=== $q ==="
  research library find --type documents -k 3 "$q"
done
```

Expected: Each query returns the newly imported document with its `library_id` (and zero `search failed` errors).

---

### Task 2: Build and Import the 4 Official Open-Access Rust Books as EPUBs

**Files:**
- Create: `~/tmp/gridrunner-rust-intake/build_rust_epubs.py`
- Stage: `~/tmp/gridrunner-rust-intake/books-src/*`, `~/tmp/gridrunner-rust-intake/books-epub/*.epub`
- Manifests: `~/tmp/gridrunner-rust-intake/manifests/book-*.json`
- Target shelf: `/home/flynn/gg-library/Computer Science & AI/books/`

**Interfaces:**
- Consumes: `git`, `python3`, `capped -m 2G -- pandoc` (3.14), `research library import`
- Produces: 4 admitted `book` records under subject `Computer Science & AI` in `/home/flynn/gg-library`, with recorded `sha256` digests in `~/tmp/gridrunner-rust-intake/manifests/imported_books.txt` for Tasks 3 and 5.

| Output EPUB | Exact Title | Author Metadata | Upstream Git Repo & Entrypoint |
| :--- | :--- | :--- | :--- |
| `embedded-rust-book.epub` | `The Embedded Rust Book` | `Rust Embedded Working Group` | `https://github.com/rust-embedded/book.git` (`src/SUMMARY.md`) |
| `embassy-book.epub` | `The Embassy Book` | `Embassy Contributors` | `https://github.com/embassy-rs/embassy.git` (`docs/index.adoc`) |
| `embedonomicon.epub` | `The Embedonomicon` | `Rust Embedded Working Group` | `https://github.com/rust-embedded/embedonomicon.git` (`src/SUMMARY.md`) |
| `rust-programming-language.epub` | `The Rust Programming Language` | `Steve Klabnik and Carol Nichols` | `https://github.com/rust-lang/book.git` (`src/SUMMARY.md`) |

- [ ] **Step 1: Shallow-clone the 4 official book repositories**

Run:

```bash
mkdir -p ~/tmp/gridrunner-rust-intake/books-src ~/tmp/gridrunner-rust-intake/books-epub
git clone --depth 1 https://github.com/rust-embedded/book.git ~/tmp/gridrunner-rust-intake/books-src/embedded-rust-book
git clone --depth 1 https://github.com/embassy-rs/embassy.git ~/tmp/gridrunner-rust-intake/books-src/embassy
git clone --depth 1 https://github.com/rust-embedded/embedonomicon.git ~/tmp/gridrunner-rust-intake/books-src/embedonomicon
git clone --depth 1 https://github.com/rust-lang/book.git ~/tmp/gridrunner-rust-intake/books-src/rust-book
```

Expected: All 4 clones exit `0`, and `src/SUMMARY.md` (mdBook repos) and `docs/index.adoc` (Embassy) exist.

- [ ] **Step 2: Write `~/tmp/gridrunner-rust-intake/build_rust_epubs.py` with include expansion**

Implement two functions in `~/tmp/gridrunner-rust-intake/build_rust_epubs.py`:
- `build_mdbook_epub(src_dir: Path, out_epub: Path, title: str, author: str) -> int`: parses every Markdown chapter link `[...](path.md)` in `src_dir/SUMMARY.md` in document order, expands mdBook directives (`{{#include path[:start:end|:anchor]}}` and `{{#rustdoc_include path[:start:end|:anchor]}}` relative to the chapter file, handling line ranges and `// ANCHOR: name` / `// ANCHOR_END: name` blocks), concatenates chapters separated by blank lines into a combined `.md` file in `~/tmp/gridrunner-rust-intake/books-epub/`, and invokes `capped -m 2G -- pandoc -f gfm -t epub3 --toc --metadata title=<title> --metadata author=<author> --resource-path=<src_dir> -o <out_epub> <combined_md>`. Returns the chapter count.
- `build_embassy_epub(docs_dir: Path, out_epub: Path, title: str, author: str) -> int`: reads `docs_dir/index.adoc` and recursively expands `include::<relpath>[...]` directives (applying `leveloffset` by prefixing `=` to included headings where specified) into a combined `.adoc` file, then invokes `capped -m 2G -- pandoc -f asciidoc -t epub3 --toc --metadata title=<title> --metadata author=<author> --resource-path=<docs_dir> -o <out_epub> <combined_adoc>`. Returns the expanded include count.

- [ ] **Step 3: Run the builder to generate all 4 EPUB3 files**

Run:

```bash
python3 ~/tmp/gridrunner-rust-intake/build_rust_epubs.py
```

Expected: Exit `0`; prints chapter/include counts and writes all 4 `.epub` files in `~/tmp/gridrunner-rust-intake/books-epub/`.

- [ ] **Step 4: Verify EPUB structure and zero unexpanded include directives (Review Focus #2)**

Run:

```bash
python3 - <<'PY'
import glob, re, zipfile
for path in sorted(glob.glob("/home/flynn/tmp/gridrunner-rust-intake/books-epub/*.epub")):
    with zipfile.ZipFile(path) as zf:
        names = zf.namelist()
        assert "META-INF/container.xml" in names, f"missing container.xml: {path}"
        xhtml = [n for n in names if n.endswith(".xhtml")]
        assert len(xhtml) >= 3, f"too few chapters ({len(xhtml)}): {path}"
        text = "\n".join(zf.read(n).decode("utf-8", errors="ignore") for n in xhtml)
        leftover_md = re.findall(r"\{\{#(?:rustdoc_)?include\b", text)
        leftover_adoc = re.findall(r"^include::[^\[]+\[", text, flags=re.M)
        print(f"{path}: {len(xhtml)} xhtml, {len(text)} chars, leftover_md={len(leftover_md)}, leftover_adoc={len(leftover_adoc)}")
        assert len(text) > 50_000, f"too little text: {path}"
        assert not leftover_md and not leftover_adoc, f"unexpanded includes in {path}"
PY
```

Expected: Exit `0`; all 4 EPUBs pass with `leftover_md=0`, `leftover_adoc=0`, and >50,000 characters of extracted text.

- [ ] **Step 5: Generate and inspect one dry-run import manifest per EPUB**

For each of the 4 EPUBs, run:

```bash
GG_LIBRARY_ACCESS_MODE=local research library import \
  --dry-run \
  --manifest ~/tmp/gridrunner-rust-intake/manifests/book-<slug>.json \
  --mode copy \
  --type book \
  --subject "Computer Science & AI" \
  --title "<Exact Title>" \
  ~/tmp/gridrunner-rust-intake/books-epub/<Output EPUB>
```

Expected: Exit `0` for all 4; inspect each manifest to verify shelf is `Computer Science & AI/books`, EPUB spine extraction succeeded, and access is `hosted-permitted`.

- [ ] **Step 6: Apply the 4 reviewed manifests and record their SHA-256 digests**

Run for each manifest:

```bash
GG_LIBRARY_ACCESS_MODE=local research library import \
  --apply ~/tmp/gridrunner-rust-intake/manifests/book-<slug>.json
```

Record `<sha256> <Output EPUB>` into `~/tmp/gridrunner-rust-intake/manifests/imported_books.txt`.
Expected: Exit `0` for all 4 applies.

- [ ] **Step 7: Verify keyword search hits all 4 imported Rust books (Review Focus #3)**

Run:

```bash
for q in "cortex-m-rt peripheral singleton" "embassy executor async stm32" "memory.x linker script embedonomicon" "ownership borrowing lifetimes rust"; do
  echo "=== $q ==="
  research library find --type books -k 3 "$q"
done
```

Expected: Each query returns the matching book with its `library_id`.

---

### Task 3: Plan and Run Spend-Gated Google Vector Indexing (Before Overnight Jobs)

**Files:**
- Read: `~/tmp/gridrunner-rust-intake/manifests/imported_datasheets.txt`, `~/tmp/gridrunner-rust-intake/manifests/imported_books.txt`
- Indexes touched (only if `--execute` approved): `~/.local/share/research/library/index.text.sqlite`, `~/.local/share/research/library/index.visual.sqlite`

**Interfaces:**
- Consumes: `research library embed-text`, `research library reindex-visual`, `research library find --json`
- Produces: Text-vector (and optionally visual-page-vector) coverage for the 9 newly added references, completed cleanly before Task 4 queues `research` jobs.

- [ ] **Step 1: Run strictly read-only dry-runs to measure exact token and USD cost (Review Focus #4)**

Run:

```bash
research library embed-text --collection documents --json
research library embed-text --collection books --json
research library reindex-visual --collection documents --max-pages-per-doc 5000 --json
```

Expected: Exit `0`, zero Google HTTP calls. Record `missing`, `passages`, `pending_pages`, and `estimated_usd` for all three outputs.

- [ ] **Step 2: Execute indexing only within Gary's approved label and cap**

- **Text vectors (`documents` + `books`):** Valid `--label` values in `gg_embed_budget.py` are `auto-2026-12` ($2.00 monthly cap), `stage2-books` ($12.00), or `stage3-rest` ($9.00). If Gary approves immediate `--execute` under `auto-2026-12` and combined `estimated_usd` fits within the remaining cap (e.g., `--max-usd 1.00`):

```bash
research library embed-text --collection documents --execute --label auto-2026-12 --max-usd 1.00
research library embed-text --collection books --execute --label auto-2026-12 --max-usd 1.00
```

- **Visual page vectors (5 datasheet PDFs only — EPUBs have no PDF pages):** Check the `reindex-visual --json` `estimated_usd` (note: `RM0008` alone is ~1,136 pages and exceeds the default `--max-pages-per-doc 120` unless targeted by `--sha256` or `--max-pages-per-doc 5000`). Only run `--execute --label auto-2026-12` (or Gary's approved label/cap) if within budget; otherwise leave visual indexing for the 05:30 daily `library-embed-update.timer` or ask Gary before spending.
- **Stop rule:** On any `budget_limit`, `meta_mismatch`, `index_unreadable`, or HTTP 429 monthly-cap stop, report the output verbatim and do not retry with altered flags.

- [ ] **Step 3: Verify merged search coverage and confirm no active lock before Task 4**

Run:

```bash
research library catalog --check
research library find --json "STM32F103 TIM2 encoder alternate function remap" | python3 -c 'import json,sys; d=json.load(sys.stdin); print(d.get("coverage"))'
```

Expected: `catalog --check` exits `0`; `coverage.searches` shows healthy search status; no embedding process is still running.

---

### Task 4: Queue the 3 Overnight DeepThought `deep` Research Jobs

**Files:**
- Write: `~/tmp/gridrunner-rust-intake/job_ids.txt`

**Interfaces:**
- Consumes: `research` CLI (`~/scripts/research`), default `deep` report type, default `auto` for `academic` and `library`
- Produces: 3 queued DeepThought job IDs written to `~/tmp/gridrunner-rust-intake/job_ids.txt` (jobs run sequentially overnight, ~10 min & ~15–25¢ each, Telegram ping on completion).

- [ ] **Step 1: Queue Job 1 — STM32F103 + `embassy-stm32` hardware budget & timer/pin design**

Run:

```bash
research "For an STM32F103C8 Blue Pill (72 MHz Cortex-M3, no FPU, 64 KB Flash, 20 KB RAM) running modern embedded Rust (embassy-stm32 and embedded-hal 1.0, 2024-2026), evaluate the feasibility, timer/pin allocation, and flash/RAM budget of simultaneously running: 4 hardware quadrature encoders (TIM1-TIM4), 4 to 8 PWM outputs (4 drive motors plus 4 steering servos at 50 Hz), 1 shared I2C bus (MPU-9250 plus 4 INA226 current sensors), and USART1 DMA serial telemetry at 57600 baud. Identify concrete STM32F103 timer/remap conflicts, Blue Pill clone quirks (C8 vs CB flash, ST-Link V2), and probe-rs/defmt overhead. Exclude AVR/Arduino microcontrollers." | tee -a ~/tmp/gridrunner-rust-intake/job_ids.txt
```

Expected: Exit `0` and prints a queued job ID. (If exit `9`, stop and report the preflight/build-reapproval notice verbatim.)

- [ ] **Step 2: Queue Job 2 — AI-agent-first embedded Rust verification & workflow**

Run:

```bash
research "For a solo robotics engineer who relies on AI coding agents to write most embedded Rust firmware while debugging primarily at the systems level (pins, timers, protocols, failsafes, bench tests), identify the highest-leverage verification harnesses, crate architecture patterns, and agent tooling as of 2024-2026. Cover splitting hardware-agnostic no_std core logic for native host cargo test, embedded-hal-mock, Renode emulation for STM32F103, strict Clippy firmware lints (forbidding unwrap/panic), documentation grounding (context7 vs docsrs-mcp), and the most common LLM failure modes with embedded-hal 1.0 and Embassy. Exclude large legacy C-to-Rust transpilers like C2Rust or TRACTOR." | tee -a ~/tmp/gridrunner-rust-intake/job_ids.txt
```

Expected: Exit `0` and prints a queued job ID.

- [ ] **Step 3: Queue Job 3 — MPU-9250 raw I2C + Madgwick/Mahony fusion on Cortex-M3 (no FPU)**

Run:

```bash
research "Compare practical no_std Rust approaches (2024-2026) for replacing SparkFun's proprietary MPU-9250 DMP firmware blob on a 72 MHz STM32F103 Cortex-M3 (no hardware FPU) over I2C: raw 6-axis accel/gyro acquisition plus a Madgwick, Mahony, or complementary attitude/heading filter at 50 to 100 Hz. Evaluate available embedded-hal 1.0 / embedded-hal-async crates versus a minimal datasheet register driver, soft-float versus fixed-point CPU and flash cost on Cortex-M3, gyro bias calibration on boot, and clean raw-IMU packet design for downstream ROS 2 robot_localization EKF fusion. Exclude full onboard EKF and outdoor GPS/magnetometer navigation." | tee -a ~/tmp/gridrunner-rust-intake/job_ids.txt
```

Expected: Exit `0` and prints a queued job ID.

- [ ] **Step 4: Confirm all 3 jobs are queued/running cleanly (Review Focus #5)**

Run:

```bash
for id in $(grep -oE '[0-9a-f-]{8,}' ~/tmp/gridrunner-rust-intake/job_ids.txt | sort -u); do
  echo "=== $id ==="
  research status "$id"
done
```

Expected: Exit `0` for all 3 job IDs; each shows `queued` or `running` with no preflight errors. Stop here for the night and let the queue finish.

---

### Task 5: Morning Review, Primary-Source Cross-Check, and GridRunner Synthesis

**Files:**
- Read: `~/tmp/gridrunner-rust-intake/job_ids.txt`, `research result <ID>` outputs, `gg-library` (`RM0008`, `DS5319`, `RM-MPU-9250A-00`, *Embassy Book*)
- Create: `/home/flynn/SkyGrid/GridRunner/docs/research/2026-12-23-embedded-rust-stm32-synthesis.md`
- Modify: `/home/flynn/SkyGrid/GridRunner/docs/research/README.md`

**Interfaces:**
- Consumes: Completed DeepThought job outputs + `gg-library` records from Tasks 1–2 + `context7`
- Produces: Single verified GridRunner research note with `library_id` citations, concrete STM32F103 pin/timer feasibility verdict, recommended Rust crate pins, and cleanup of `~/tmp/gridrunner-rust-intake/`.

- [ ] **Step 1: Check completion status, billing notices, and source-saving outcomes for all 3 jobs**

Run for each job ID in `~/tmp/gridrunner-rust-intake/job_ids.txt`:

```bash
research status <ID>
research result <ID>
```

Expected: All 3 jobs show completed (`exit 0`). Record measured/estimated/unknown spend per job and any newly auto-saved primary papers from `source_saving_status`.

- [ ] **Step 2: Cross-check load-bearing hardware & crate claims against primary sources (Review Focus #5)**

Before copying any numeric claim into GridRunner docs:
- Verify every claimed STM32F103 timer channel, alternate-function remap (`AFIO_MAPR`), and pin assignment against `RM0008` and `DS5319` in `gg-library` (`research library find --type documents ...` / `research library page ...`).
- Verify every claimed MPU-9250 / INA226 register address against `RM-MPU-9250A-00` and `SBOS547` in `gg-library`.
- Verify every recommended Rust crate name and `embedded-hal` 1.0 compatibility via `context7` (`resolve-library-id` + `query-docs`).

Expected: Any discrepancy between a GPTR report and primary silicon manuals / `docs.rs` is explicitly corrected and noted.

- [ ] **Step 3: Write `/home/flynn/SkyGrid/GridRunner/docs/research/2026-12-23-embedded-rust-stm32-synthesis.md` and update `README.md`**

Create `/home/flynn/SkyGrid/GridRunner/docs/research/2026-12-23-embedded-rust-stm32-synthesis.md` containing:
1. Verdict on STM32F103C8 + `embassy-stm32` feasibility (especially 4× encoders + 4–8× PWM + I2C + USART1 DMA — flag clearly if Blue Pill timer count forces external PCA9685 PWM or fewer hardware encoders).
2. Verified crate stack & pinned versions (`embassy-stm32`, `embedded-hal` 1.0, `probe-rs`, `defmt`, `ina226`, IMU/filter).
3. Recommended AI-agent verification harness (`no_std` core crate + `cargo test` + `embedded-hal-mock` + Clippy lints + `probe-rs` on `tr0n`).
4. `gg-library` reference table citing exact `library_id` (SHA prefix / ID) for all 5 datasheets, 4 books, and any newly saved primary papers.
5. Billing summary (measured / estimated / unknown) for the 3 research runs.

Add a bullet entry for `2026-12-23-embedded-rust-stm32-synthesis.md` in `/home/flynn/SkyGrid/GridRunner/docs/research/README.md`.

- [ ] **Step 4: Clean up staging files and verify clean Git status**

Run:

```bash
rm -rf ~/tmp/gridrunner-rust-intake/books-src ~/tmp/gridrunner-rust-intake/datasheets ~/tmp/gridrunner-rust-intake/books-epub
git -C /home/flynn/SkyGrid/GridRunner status
```

Expected: Zero PDFs, EPUBs, or cloned repos anywhere inside `/home/flynn/SkyGrid/GridRunner`; only the two Markdown files under `docs/research/` (plus this plan file) appear in `git status`. **Do not commit or push until Gary asks.**
