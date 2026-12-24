"""Headless Build123d prototype part driven by simulation/rover_geometry.py.

Builds the pin-universal kingpin block (Section 2 of the chassis corner layout)
with orthogonal fore-aft (Y) and vertical kingpin (Z) pin bores, checks the
LulzBot Mini print envelope, and exports STEP, STL, SVG, and DXF headlessly.
"""

from __future__ import annotations

from pathlib import Path
import sys

_REPO_ROOT = Path(__file__).resolve().parent.parent
_SIM_DIR = _REPO_ROOT / "simulation"
if str(_SIM_DIR) not in sys.path:
    sys.path.insert(0, str(_SIM_DIR))

from build123d import (  # noqa: E402
    Axis,
    Box,
    BuildPart,
    Cylinder,
    ExportDXF,
    ExportSVG,
    LineType,
    Mode,
    Part,
    Unit,
    export_step,
    export_stl,
    fillet,
)
import rover_geometry as rg  # noqa: E402


def build_kingpin_block(edge_mm: float = rg.BLOCK, bore_d_mm: float = 3.2) -> Part:
    """Return a valid solid kingpin block with orthogonal Y and Z pin bores."""
    if edge_mm <= bore_d_mm:
        raise ValueError(f"edge_mm ({edge_mm}) must exceed bore_d_mm ({bore_d_mm})")

    radius = bore_d_mm / 2.0
    chamfer_r = min(0.6, (edge_mm - bore_d_mm) * 0.1)

    with BuildPart() as builder:
        Box(edge_mm, edge_mm, edge_mm)
        fillet(builder.edges(), radius=chamfer_r)
        # Vertical kingpin pin bore (Z) and fore-aft arm-stem hinge bore (Y).
        Cylinder(radius=radius, height=edge_mm + 2.0, mode=Mode.SUBTRACT)
        Cylinder(
            radius=radius,
            height=edge_mm + 2.0,
            rotation=(90, 0, 0),
            mode=Mode.SUBTRACT,
        )

    part = builder.part
    assert part is not None
    return part


def check_print_envelope(part: Part, max_mm: float = rg.ENV) -> tuple[float, float, float]:
    """Validate manifold solidity and verify bounding box fits within max_mm."""
    if not part.is_valid:
        raise ValueError("Part geometry is not valid")
    if part.volume <= 0.0:
        raise ValueError("Part volume must be positive")

    bb = part.bounding_box()
    dims = (float(bb.size.X), float(bb.size.Y), float(bb.size.Z))
    if any(axis_len > max_mm for axis_len in dims):
        raise ValueError(
            f"Part dimensions {dims} exceed print envelope limit {max_mm} mm"
        )
    return dims


def export_part_artifacts(part: Part, out_dir: Path, stem: str) -> dict[str, Path]:
    """Export STEP, STL, and true-scale orthographic SVG & DXF headlessly."""
    out_dir.mkdir(parents=True, exist_ok=True)

    step_path = out_dir / f"{stem}.step"
    stl_path = out_dir / f"{stem}.stl"
    svg_path = out_dir / f"{stem}.svg"
    dxf_path = out_dir / f"{stem}.dxf"

    export_step(part, str(step_path))
    export_stl(part, str(stl_path))

    view = part.drawing_view((0, 0, 100), up=Axis.Y.direction)

    exporter_svg = ExportSVG(unit=Unit.MM, scale=1.0)
    exporter_svg.add_layer("Visible")
    exporter_svg.add_layer("Hidden", line_color=0x969696, line_type=LineType.ISO_DASH)
    exporter_svg.add_shape(view.visible, layer="Visible")
    if len(view.hidden.edges()) > 0:
        exporter_svg.add_shape(view.hidden, layer="Hidden")
    exporter_svg.write(str(svg_path))

    exporter_dxf = ExportDXF(unit=Unit.MM)
    exporter_dxf.add_layer("Visible")
    exporter_dxf.add_shape(view.visible, layer="Visible")
    exporter_dxf.write(str(dxf_path))

    return {
        "step": step_path,
        "stl": stl_path,
        "svg": svg_path,
        "dxf": dxf_path,
    }


def main() -> None:
    part = build_kingpin_block()
    dims = check_print_envelope(part)
    out = export_part_artifacts(part, _REPO_ROOT / "cad" / "out", "kingpin_block")
    print(f"kingpin_block OK: dims={dims}, volume={part.volume:.2f} mm^3")
    for kind, path in out.items():
        print(f"  {kind}: {path}")


if __name__ == "__main__":
    main()
