"""Static consistency checks between URDF, SRDF, controller config and world."""
import os
import xml.etree.ElementTree as ET

import xacro
import yaml

PKG = os.path.join(os.path.dirname(__file__), "..")


def _urdf():
    doc = xacro.process_file(os.path.join(PKG, "urdf", "panda_pnp.urdf.xacro"),
                             mappings={"controllers_file": "/tmp/none.yaml"})
    return ET.fromstring(doc.toxml())


def test_urdf_has_arm_and_fingers():
    root = _urdf()
    joints = {j.get("name"): j.get("type") for j in root.findall("joint")}
    for i in range(1, 8):
        assert joints[f"panda_joint{i}"] == "revolute"
    assert joints["panda_finger_joint1"] == "prismatic"
    assert joints["panda_finger_joint2"] == "prismatic"
    # every link with geometry must have an inertial so Gazebo can simulate it
    for link in root.findall("link"):
        if link.find("collision") is not None:
            assert link.find("inertial") is not None, link.get("name")


def test_srdf_references_existing_links_and_joints():
    root = _urdf()
    links = {lk.get("name") for lk in root.findall("link")}
    joints = {j.get("name") for j in root.findall("joint")}
    srdf = ET.parse(os.path.join(PKG, "config", "panda.srdf")).getroot()
    for dc in srdf.findall("disable_collisions"):
        assert dc.get("link1") in links and dc.get("link2") in links
    for gs in srdf.findall("group_state"):
        for j in gs.findall("joint"):
            assert j.get("name") in joints


def test_controllers_cover_ros2_control_joints():
    root = _urdf()
    rc_joints = {j.get("name") for j in root.find("ros2_control").findall("joint")}
    with open(os.path.join(PKG, "config", "ros2_controllers.yaml")) as f:
        cfg = yaml.safe_load(f)
    ctrl = set(cfg["panda_arm_controller"]["ros__parameters"]["joints"]) | set(
        cfg["panda_hand_controller"]["ros__parameters"]["joints"])
    assert ctrl == rc_joints


def _objects():
    with open(os.path.join(PKG, "config", "objects.yaml")) as f:
        return yaml.safe_load(f)


def test_world_objects_have_detachable_joints():
    world = ET.parse(os.path.join(PKG, "worlds", "pnp_cell.sdf")).getroot()
    models = {m.get("name") for m in world.iter("model")}
    root = _urdf()
    children = {p.find("child_model").text for p in root.iter("plugin")
                if p.find("child_model") is not None}
    assert children == set(_objects()["objects"])
    assert children <= models
    assert "rgbd_camera" in models
    for color in _objects()["bins"]:
        assert f"bin_{color}" in models


def test_world_geometry_matches_catalogue():
    world = ET.parse(os.path.join(PKG, "worlds", "pnp_cell.sdf")).getroot()
    cell = _objects()
    for model in world.iter("model"):
        name = model.get("name")
        if name in cell["objects"]:
            spec = cell["objects"][name]
            geom = model.find("link/collision/geometry")
            if spec["shape"] == "box":
                size = [float(v) for v in geom.find("box/size").text.split()]
                assert size == spec["size"]
            else:
                r = float(geom.find("cylinder/radius").text)
                length = float(geom.find("cylinder/length").text)
                assert [2 * r, 2 * r, length] == spec["size"]
        if name.startswith("bin_"):
            b = cell["bins"][name[4:]]
            pose = [float(v) for v in model.find("pose").text.split()]
            assert pose[:2] == b["center"]


def test_world_objects_publish_ground_truth_and_are_bridged():
    world = ET.parse(os.path.join(PKG, "worlds", "pnp_cell.sdf")).getroot()
    with open(os.path.join(PKG, "config", "gz_bridge.yaml")) as f:
        bridge = yaml.safe_load(f)
    gz_topics = {e.get("gz_topic_name") for e in bridge}
    for model in world.iter("model"):
        if model.get("name") in _objects()["objects"]:
            plugins = [p.get("name") for p in model.findall("plugin")]
            assert "gz::sim::systems::PosePublisher" in plugins
            assert f"/model/{model.get('name')}/pose" in gz_topics
            assert f"/pnp/sim/attach/{model.get('name')}" in gz_topics
