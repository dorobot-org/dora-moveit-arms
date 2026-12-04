"""The MuJoCo model of every package: loads, keeps its assets inside the package, agrees with the description."""
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np
import pytest

from helpers import packages
from dora_moveit.description.package import load_package
from dora_mujoco.arm_adapter import JointMap


def sim_adapters():
    return [(p, a) for p in packages() for a in sorted(load_package(p).adapters.values(), key=lambda a: a.name)
            if a.kind == "sim"]


SIMS = sim_adapters()
IDS = [a.name for _, a in SIMS]


def joint_map_path(pkg, adapter):
    """The adapter's ARM_JOINT_MAP with @PKG@ expanded, or None."""
    raw = adapter.env.get("ARM_JOINT_MAP")
    return Path(raw.replace("@PKG@", str(pkg))) if raw else None


def asset_files(xml_path: Path, seen=None):
    """Every file the MJCF loads: (attribute description, resolved path), following <include>."""
    seen = seen if seen is not None else set()
    xml_path = xml_path.resolve()
    if xml_path in seen:
        return []
    seen.add(xml_path)
    base = xml_path.parent
    root = ET.parse(xml_path).getroot()
    compiler = root.find("compiler")
    meshdir = compiler.get("meshdir", "") if compiler is not None else ""
    texturedir = compiler.get("texturedir", "") if compiler is not None else ""
    assetdir = compiler.get("assetdir", "") if compiler is not None else ""
    found = []
    for label, d in (("meshdir", meshdir or assetdir), ("texturedir", texturedir or assetdir)):
        if d:
            found.append((label, (base / d).resolve()))
    for el in root.iter():
        for attr, value in el.attrib.items():
            if not (attr == "file" or attr.startswith("file")):
                continue
            if el.tag == "include":
                found += asset_files(base / value, seen)
                continue
            d = texturedir or assetdir if el.tag == "texture" else meshdir or assetdir
            found.append((f"{el.tag}.{attr}={value}", (base / d / value).resolve()))
    return found


@pytest.mark.parametrize("pkg,adapter", SIMS, ids=IDS)
def test_model_loads_and_assets_stay_inside_package(pkg, adapter):
    assert adapter.model is not None
    mujoco.MjModel.from_xml_path(str(adapter.model))
    root = pkg.resolve()
    files = asset_files(adapter.model)
    for label, path in files:
        assert path == root or root in path.parents, f"{label} resolves outside the package: {path}"
        assert path.exists(), f"{label}: {path} does not exist"


@pytest.mark.parametrize("pkg,adapter", SIMS, ids=IDS)
def test_joint_map_names_ranges_dof(pkg, adapter):
    desc = load_package(pkg).arm(adapter.arm)
    model = mujoco.MjModel.from_xml_path(str(adapter.model))
    jm = JointMap.load(model, desc, joint_map_path(pkg, adapter))
    for chain in desc.chains:
        names = jm.mujoco_names[chain.name]
        assert len(names) == len(chain.joints)
        for mj_name, joint in zip(names, chain.joints):
            jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, mj_name)
            lo, hi = model.jnt_range[jid]
            assert abs(lo - joint.lower) <= 1e-6, f"{joint.name}: lower {lo} vs {joint.lower}"
            assert abs(hi - joint.upper) <= 1e-6, f"{joint.name}: upper {hi} vs {joint.upper}"


_LM3_SIMS = [s for s in SIMS if s[0].name == "lebai_lm3"]


@pytest.mark.parametrize("pkg,adapter", _LM3_SIMS, ids=[f"{p.name}-{a.name}" for p, a in _LM3_SIMS])
def test_lm3_home_keyframe_matches_description(pkg, adapter):
    """LM3 only: its model's home keyframe equals the description's home. UR5e's and SO-101's models have a home keyframe too; it is not checked."""
    desc = load_package(pkg).arm(adapter.arm)
    model = mujoco.MjModel.from_xml_path(str(adapter.model))
    data = mujoco.MjData(model)
    assert model.nq == model.nu == 6
    mujoco.mj_resetDataKeyframe(model, data, 0)
    home = np.array(desc.chains[0].named_poses["home"])
    np.testing.assert_allclose(data.qpos, home, atol=1e-9)
    np.testing.assert_allclose(data.ctrl, home, atol=1e-9)
