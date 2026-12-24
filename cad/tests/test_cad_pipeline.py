from pathlib import Path

import pytest

import rover_geometry as rg
from export_kingpin_block import (
    build_kingpin_block,
    check_print_envelope,
    export_part_artifacts,
)


def test_kingpin_block_valid_and_within_print_envelope():
    part = build_kingpin_block()
    assert part.is_valid
    assert 0.0 < part.volume < rg.BLOCK**3

    dims = check_print_envelope(part, max_mm=rg.ENV)
    assert dims == pytest.approx((rg.BLOCK, rg.BLOCK, rg.BLOCK), abs=1e-3)


def test_print_envelope_rejects_oversized_part():
    oversized = build_kingpin_block(edge_mm=rg.ENV + 5.0)
    with pytest.raises(ValueError, match="envelope"):
        check_print_envelope(oversized, max_mm=rg.ENV)


def test_export_part_artifacts_writes_step_stl_svg_dxf(tmp_path: Path):
    part = build_kingpin_block()
    out = export_part_artifacts(part, tmp_path, "kingpin_block")

    assert set(out.keys()) == {"step", "stl", "svg", "dxf"}
    for ext, path in out.items():
        assert path.exists(), f"missing {ext} export: {path}"
        assert path.stat().st_size > 0, f"empty {ext} export: {path}"
