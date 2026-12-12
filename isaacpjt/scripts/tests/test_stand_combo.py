import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "check"))
import stand_check as sc  # noqa: E402

R1 = "--match-train-friction --control-loop post --actuator dcmotor --match-train ext_forces,damping,depenetration,solver,asset"


def _o(name):
    return " ".join(sc.combo_opts(sc.COMBOS[name][0]))


def test_combos():
    assert _o("R1") == R1
    assert _o("R2") == R1.replace(" --actuator dcmotor", "")
    assert _o("R3") == R1.replace(" --control-loop post", "")
    assert _o("R4") == R1.replace(" --match-train ", " --ground-plane --match-train ")
    assert _o("R5") == R1 + ",max_velocity_rad"
    assert "max_velocity," in _o("R5b") and "max_velocity_rad" not in _o("R5b")


def test_custom_and_errors():
    assert sc.parse_combos("R1,my=b+e2")[1][:2] == ("my", ["b", "e2"])
    for bad in ("R9", "x=b+zz", "x=e7+e7r", "../x=b"):
        with pytest.raises(ValueError):
            sc.parse_combos(bad)


def test_policies(tmp_path):
    p = tmp_path / "policy.pt"
    p.write_bytes(b"x")
    assert sc.parse_policies(f"hf=,ares={p}") == [("hf", ""), ("ares", str(p))]
    with pytest.raises(ValueError):
        sc.parse_policies("ares=/no/such/file.pt")
