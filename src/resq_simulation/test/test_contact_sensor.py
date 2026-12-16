"""The evaluation bumper must list collision names that exist after the URDF-to-SDF merge.

A wrong name is skipped by gz-sim without an error and looks like "no collisions", so this checks the names.
Skipped if xacro or gz is not installed.
"""
import os
import shutil
import subprocess
import xml.etree.ElementTree as ET

import pytest

XACRO = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "resq_robot_description", "urdf",
                     "resq.urdf.xacro")

pytestmark = pytest.mark.skipif(shutil.which("xacro") is None or shutil.which("gz") is None,
                                reason="xacro or gz not installed")


@pytest.fixture(scope="module")
def model(tmp_path_factory):
    urdf = tmp_path_factory.mktemp("urdf") / "resq.urdf"
    urdf.write_text(subprocess.run(["xacro", XACRO], check=True, capture_output=True, text=True).stdout)
    sdf = subprocess.run(["gz", "sdf", "-p", str(urdf)], check=True, capture_output=True, text=True).stdout
    return ET.fromstring(sdf).find(".//model")


def test_sensor_lists_only_collisions_of_its_own_link(model):
    sensors = [(link, s) for link in model.findall("link") for s in link.findall("sensor")
               if s.get("name") == "eval_bumper"]
    assert len(sensors) == 1
    link, sensor = sensors[0]
    assert sensor.get("type") == "contact" and sensor.find("topic").text == "/resq_eval/contacts"
    listed = [c.text for c in sensor.find("contact").findall("collision")]
    assert len(listed) == 3
    # gz-sim's Contact system publishes on <contact><topic>; the sensor's own <topic> alone is ignored
    assert sensor.find("contact/topic").text == "/resq_eval/contacts"
    own = {c.get("name") for c in link.findall("collision")}
    assert set(listed) <= own, f"not on the sensor's link: {set(listed) - own}"
    assert any("chassis" in n for n in listed)
    assert any("guard_left" in n for n in listed) and any("guard_right" in n for n in listed)
    assert not [n for n in listed if "caster" in n or "wheel" in n]


def test_casters_keep_zero_friction(model):
    casters = [c for link in model.findall("link") for c in link.findall("collision") if "caster" in c.get("name")]
    assert len(casters) == 2
    for c in casters:
        assert float(c.find("surface/friction/ode/mu").text) == 0.0
        assert float(c.find("surface/friction/ode/mu2").text) == 0.0


def test_guards_cover_the_wheels_without_touching_the_floor(model):
    wheels = {c.get("name") for link in model.findall("link") if "wheel" in link.get("name")
              for c in link.findall("collision")}
    assert wheels                                   # the wheels are separate links and stay unlisted
    base = next(link for link in model.findall("link") if link.get("name") == "base_footprint")
    guards = [c for c in base.findall("collision") if "guard" in c.get("name")]
    assert len(guards) == 2
    for g in guards:
        x, y, z = (float(v) for v in g.find("pose").text.split()[:3])
        sx, sy, sz = (float(v) for v in g.find("geometry/box/size").text.split())
        assert abs(abs(y) - 0.191) < 1e-6 and z - sz / 2 > 0.01      # above the floor
        assert abs(y) + sy / 2 >= 0.23 - 1e-6                         # reaches the wheel sphere's outer edge
