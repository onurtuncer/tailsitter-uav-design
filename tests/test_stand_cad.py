"""Solid-model tests of the thrust stand (ADR-0037).  Need CadQuery."""
from pathlib import Path

import pytest
import yaml

pytest.importorskip("cadquery")

from conceptual_design.detail import printing  # noqa: E402
from conceptual_design.detail.analysis import interferences  # noqa: E402
from conceptual_design.detail.stand_cad import DOWN, StandModel, contacts, is_moving, moved  # noqa: E402

CFG = yaml.safe_load((Path(__file__).resolve().parents[1] / "config/detail_design.yaml").read_text())


@pytest.fixture(scope="module")
def m():
    return StandModel(CFG)


def test_every_part_is_one_solid_and_nothing_overlaps(m):
    assert all(len(p.solid.solids().vals()) == 1 for p in m.parts.values())
    assert interferences(m) == [] and contacts(m) == []


def test_sliding_group_presses_both_cells_and_only_when_pushed(m):
    """Thrust closes the shaft on the 10 kg cell; torque closes the arm on the 1 kg cell."""
    def hits(turn, slide):
        return {n for A in moved(m, turn, slide).values() for n in ("cell_torque", "S09_1_acorn")
                if A.intersect(m.parts[n].solid.val()).Volume() > .5}
    assert hits(0, 0) == set() and hits(0, 2) == set()
    assert hits(0, -.3) == {"S09_1_acorn"}
    left_down, left_up = hits(-1, 0), hits(1, 0)
    assert {"cell_torque"} in (left_down, left_up) and set() in (left_down, left_up)
    assert is_moving("drum") and not is_moving("bearing_base_1")


def test_propeller_torque_turns_the_arm_onto_its_cell(m):
    """The propeller turns clockwise seen from behind, so the body is pushed the other way: left side down."""
    c = m.parts["S08_1_acorn"].solid.val().Center()
    assert c.y < 0 and m.parts["cell_torque"].solid.val().Center().z > c.z      # y right, z down


@pytest.mark.parametrize("name", sorted(DOWN))
def test_printed_parts_need_no_support(m, name):
    key = name if name in m.parts else f"{name}_1"
    v = printing.check(m.parts[key].solid.val(), DOWN[name])
    assert v["ledge"] <= CFG["printer"]["max_ledge"] and v["bridge"] <= CFG["printer"]["max_bridge"]
