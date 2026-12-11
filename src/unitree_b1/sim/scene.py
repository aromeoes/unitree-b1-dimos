"""The simulated world as MJCF: a 14 x 10 m lab sized for a B1, furnished with the textured office furniture from
DimOS's office_555 scene (chairs, sofa, plants, monitors, fridge... things the object detector knows), the B1 from
Unitree's meshes with its 12 leg joints, and a person.

Everything is kinematic: positions are written into qpos and only kinematics run (no contacts, no dynamics). The
B1's motion comes from B1Model; this file only draws it.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
import xml.etree.ElementTree as ET

ASSETS = Path(__file__).resolve().parent / "assets"
B1_MESHES = ASSETS / "b1"

ROOM_X = 14.0
ROOM_Y = 10.0
WALL_H = 2.6
WALL_T = 0.12

# Head camera (URDF head_camera_1, moved 2 cm forward so the trunk shell never fills the frame) and the lidar mount.
CAMERA_POS = (0.505, 0.0, 0.0255)
CAMERA_FOVY = 78.0  # the B1 head cameras are wide angle stereo; 78 vertical is about 95 horizontal at 4:3
LIDAR_POS = (-0.05, 0.0, 0.16)  # on the back, a Mid-360 on the dock: the stock B1 has no lidar

_HIP = {"FR": (0.3455, -0.072), "FL": (0.3455, 0.072), "RR": (-0.3455, -0.072), "RL": (-0.3455, 0.072)}
_HIP_MESH_QUAT = {"FR": "0 1 0 0", "FL": "1 0 0 0", "RR": "0 0 0 1", "RL": "0 0 1 0"}

# (kind in office_555, x, y, yaw degrees). The robot starts at (-5, 0) facing +x.
FURNITURE: list[tuple[str, float, float, float]] = [
    # lounge, north east
    ("sofa", 4.6, 4.25, 180),
    ("table", 4.6, 3.0, 0),
    ("houseplant_tall", 6.5, 4.4, 0),
    ("houseplant_round", 2.4, 4.4, 0),
    # office row, north west
    ("desk", -4.8, 4.35, 180),
    ("desk", -2.6, 4.35, 180),
    ("office_chair", -4.8, 3.55, 20),
    ("office_chair", -2.6, 3.6, -15),
    ("drawer_cabinet", -6.5, 4.5, 180),
    # storage, south
    ("steel_shelves", -4.5, -4.55, 0),
    ("steel_shelves", -2.3, -4.55, 0),
    ("cardboard_box", -0.9, -4.3, 10),
    ("wooden_crate", -6.3, -4.2, 30),
    ("tool_cart", 0.2, -3.9, 90),
    # kitchen corner, south east
    ("fridge", 6.55, -4.45, 0),
    ("trash_can_round", 5.6, -4.6, 0),
    ("monobloc_chair", 4.6, -3.2, 200),
    ("monobloc_chair", 3.4, -3.4, 150),
    ("table", 4.0, -4.1, 0),
    # middle
    ("houseplant_tall", 1.15, 1.9, 0),
    ("bookcase", 1.2, -2.8, 90),
]

# Partition wall along x = 1.0 with a 2.4 m door between y = -0.5 and y = 1.9 (B1 is 0.5 m wide).
WALLS: list[tuple[float, float, float, float]] = [  # x0, y0, x1, y1
    (-ROOM_X / 2, -ROOM_Y / 2, ROOM_X / 2, -ROOM_Y / 2),
    (-ROOM_X / 2, ROOM_Y / 2, ROOM_X / 2, ROOM_Y / 2),
    (-ROOM_X / 2, -ROOM_Y / 2, -ROOM_X / 2, ROOM_Y / 2),
    (ROOM_X / 2, -ROOM_Y / 2, ROOM_X / 2, ROOM_Y / 2),
    (1.0, -ROOM_Y / 2, 1.0, -2.2),
    (1.0, 1.9 + 1.4, 1.0, ROOM_Y / 2),
]

# The person's walk: a loop through both halves of the room.
PERSON_ROUTE: list[tuple[float, float]] = [
    (-1.5, -1.0), (-1.0, 2.2), (2.2, 2.4), (5.0, 1.4), (5.5, -1.6), (2.6, -1.5), (1.9, 0.6), (-2.5, 0.9),
    (-3.6, -2.4),
]  # fmt: skip


@dataclass
class Kit:
    meshes: dict[str, str]  # mesh name -> obj file
    geoms: list[dict[str, str]]  # visual geoms (attributes)


def _office_555() -> Path | None:
    try:
        from dimos.utils.data import get_data

        path = Path(get_data("mujoco_office_555"))
        return path if (path / "scene_office_555.xml").exists() else None
    except Exception:
        return None


def load_kits(office: Path, kinds: set[str]) -> dict[str, Kit]:
    """The visual geoms of the first instance of each furniture kind, with the meshes they use."""
    root = ET.parse(office / "scene_office_555.xml").getroot()
    mesh_files = {m.get("name"): m.get("file") for m in root.iter("mesh")}
    kits: dict[str, Kit] = {}
    for body in root.iter("body"):
        name = body.get("name") or ""
        kind = name.rsplit("_", 1)[0]
        if kind not in kinds or kind in kits or not name.endswith("_1"):
            continue
        meshes: dict[str, str] = {}
        geoms = []
        for geom in body.findall("geom"):
            if geom.get("group") != "1":
                continue
            attrs = {
                k: v for k, v in geom.attrib.items() if k in ("type", "mesh", "rgba", "pos", "quat", "size", "material")
            }
            if "mesh" in attrs:
                meshes[attrs["mesh"]] = str(office / "meshes" / mesh_files[attrs["mesh"]])
            geoms.append(attrs)
        kits[kind] = Kit(meshes, geoms)
    return kits


def _quat_z(degrees: float) -> str:
    half = math.radians(degrees) / 2
    return f"{math.cos(half):.6f} 0 0 {math.sin(half):.6f}"


def _b1_body(worldbody: ET.Element) -> None:
    dark = "0.13 0.135 0.145 1"
    darker = "0.07 0.07 0.075 1"
    trunk = ET.SubElement(worldbody, "body", name="b1", pos="0 0 0.58")
    ET.SubElement(trunk, "freejoint", name="b1_root")
    ET.SubElement(trunk, "geom", name="b1_trunk", type="mesh", mesh="b1_trunk", rgba=dark, group="2", contype="0",
                  conaffinity="0", mass="29.45")  # fmt: skip
    # the extension dock and the second module on the back, as the friend's photos show
    ET.SubElement(trunk, "geom", name="b1_dock", type="box", size="0.14 0.1 0.035", pos="-0.05 0 0.125",
                  rgba="0.2 0.2 0.22 1", group="2", contype="0", conaffinity="0", mass="0")  # fmt: skip
    ET.SubElement(trunk, "geom", name="b1_lidar", type="cylinder", size="0.033 0.03", pos=" ".join(map(str, LIDAR_POS)),
                  rgba="0.85 0.85 0.85 1", group="2", contype="0", conaffinity="0", mass="0")  # fmt: skip
    ET.SubElement(trunk, "camera", name="head_camera", pos=" ".join(map(str, CAMERA_POS)), xyaxes="0 -1 0 0 0 1",
                  fovy=str(CAMERA_FOVY))  # fmt: skip
    ET.SubElement(trunk, "site", name="lidar_site", pos=" ".join(map(str, LIDAR_POS)), size="0.01")
    for leg, (hx, hy) in _HIP.items():
        side = -1 if leg[1] == "R" else 1
        hip = ET.SubElement(trunk, "body", name=f"{leg}_hip", pos=f"{hx} {hy} 0")
        ET.SubElement(hip, "joint", name=f"{leg}_hip_joint", axis="1 0 0", range="-0.75 0.75")
        ET.SubElement(hip, "geom", type="mesh", mesh="b1_hip", quat=_HIP_MESH_QUAT[leg], rgba=dark, group="2",
                      contype="0", conaffinity="0", mass="2.15")  # fmt: skip
        thigh = ET.SubElement(hip, "body", name=f"{leg}_thigh", pos=f"0 {side * 0.12675} 0")
        ET.SubElement(thigh, "joint", name=f"{leg}_thigh_joint", axis="0 1 0", range="-1 3.5")
        ET.SubElement(thigh, "geom", type="mesh", mesh="b1_thigh_mirror" if side < 0 else "b1_thigh", rgba=dark,
                      group="2", contype="0", conaffinity="0", mass="4.3")  # fmt: skip
        calf = ET.SubElement(thigh, "body", name=f"{leg}_calf", pos="0 0 -0.35")
        ET.SubElement(calf, "joint", name=f"{leg}_calf_joint", axis="0 1 0", range="-2.6 -0.6")
        ET.SubElement(calf, "geom", type="mesh", mesh="b1_calf", rgba=darker, group="2", contype="0", conaffinity="0",
                      mass="1.05")  # fmt: skip
        ET.SubElement(calf, "geom", type="sphere", size="0.04", pos="0 0 -0.35", rgba="0.05 0.05 0.05 1", group="2",
                      contype="0", conaffinity="0", mass="0")  # fmt: skip


def _person_body(worldbody: ET.Element) -> None:
    """A walking person from primitives, 1.75 m: jeans, a red shirt, skin, hair, shoes. Arms and legs are separate
    bodies with joints so the walk can be animated, and are kept apart from the torso so the silhouette reads as a
    person to the object detector."""
    skin, shirt, jeans, shoes, hair = (
        "0.87 0.69 0.57 1",
        "0.75 0.14 0.13 1",
        "0.17 0.24 0.42 1",
        "0.12 0.1 0.09 1",
        "0.18 0.12 0.07 1",
    )
    g = {"contype": "0", "conaffinity": "0", "group": "0", "mass": "1"}
    person = ET.SubElement(worldbody, "body", name="person", pos="-1.5 -1 0")
    ET.SubElement(person, "freejoint", name="person_root")
    # torso: chest wider than waist, hips in jeans
    ET.SubElement(person, "geom", type="ellipsoid", size="0.11 0.19 0.2", pos="0 0 1.26", rgba=shirt, **g)
    ET.SubElement(person, "geom", type="ellipsoid", size="0.1 0.16 0.14", pos="0 0 1.06", rgba=shirt, **g)
    ET.SubElement(person, "geom", type="ellipsoid", size="0.1 0.165 0.1", pos="0 0 0.93", rgba=jeans, **g)
    # neck and head
    ET.SubElement(person, "geom", type="capsule", fromto="0 0 1.44 0 0 1.52", size="0.045", rgba=skin, **g)
    ET.SubElement(person, "geom", type="ellipsoid", size="0.095 0.08 0.115", pos="0.01 0 1.62", rgba=skin, **g)
    ET.SubElement(person, "geom", type="ellipsoid", size="0.1 0.088 0.075", pos="-0.012 0 1.68", rgba=hair, **g)
    ET.SubElement(person, "geom", type="sphere", size="0.012", pos="0.095 0.03 1.64", rgba="0.15 0.1 0.08 1", **g)
    ET.SubElement(person, "geom", type="sphere", size="0.012", pos="0.095 -0.03 1.64", rgba="0.15 0.1 0.08 1", **g)
    for side, y in (("l", 0.095), ("r", -0.095)):
        leg = ET.SubElement(person, "body", name=f"person_{side}_leg", pos=f"0 {y} 0.9")
        ET.SubElement(leg, "joint", name=f"person_{side}_hip", axis="0 1 0")
        ET.SubElement(leg, "geom", type="capsule", fromto="0 0 0 0 0 -0.42", size="0.07", rgba=jeans, **g)
        shin = ET.SubElement(leg, "body", name=f"person_{side}_shin", pos="0 0 -0.42")
        ET.SubElement(shin, "joint", name=f"person_{side}_knee", axis="0 1 0")
        ET.SubElement(shin, "geom", type="capsule", fromto="0 0 0 0 0 -0.4", size="0.055", rgba=jeans, **g)
        ET.SubElement(shin, "geom", type="box", size="0.12 0.048 0.035", pos="0.045 0 -0.445", rgba=shoes, **g)
        arm = ET.SubElement(person, "body", name=f"person_{side}_arm", pos=f"0 {y * 2.35} 1.4")
        ET.SubElement(arm, "joint", name=f"person_{side}_shoulder", axis="0 1 0")
        ET.SubElement(arm, "geom", type="sphere", size="0.06", rgba=shirt, **g)
        ET.SubElement(
            arm, "geom", type="capsule", fromto=f"0 {y * 0.25} 0 0 {y * 0.35} -0.27", size="0.045", rgba=shirt, **g
        )
        ET.SubElement(
            arm,
            "geom",
            type="capsule",
            fromto=f"0 {y * 0.35} -0.29 0.05 {y * 0.35} -0.52",
            size="0.037",
            rgba=skin,
            **g,
        )
        ET.SubElement(
            arm, "geom", type="ellipsoid", size="0.03 0.02 0.05", pos=f"0.06 {y * 0.35} -0.58", rgba=skin, **g
        )


def build_xml(with_furniture: bool = True) -> str:
    root = ET.Element("mujoco", model="b1_lab")
    ET.SubElement(root, "compiler", angle="radian")
    ET.SubElement(root, "option", timestep="0.01")
    visual = ET.SubElement(root, "visual")
    ET.SubElement(visual, "headlight", ambient="0.35 0.35 0.35", diffuse="0.4 0.4 0.4", specular="0 0 0")
    ET.SubElement(visual, "quality", shadowsize="2048")
    ET.SubElement(visual, "global", offwidth="1280", offheight="960")
    ET.SubElement(visual, "map", znear="0.01", zfar="60")
    asset = ET.SubElement(root, "asset")
    ET.SubElement(asset, "texture", name="sky", type="skybox", builtin="gradient", rgb1="0.75 0.8 0.86",
                  rgb2="0.95 0.95 0.97", width="256", height="1536")  # fmt: skip
    ET.SubElement(asset, "texture", name="floor", type="2d", builtin="checker", rgb1="0.62 0.55 0.46",
                  rgb2="0.58 0.51 0.42", width="512", height="512", mark="edge", markrgb="0.5 0.44 0.36")  # fmt: skip
    ET.SubElement(asset, "material", name="floor", texture="floor", texrepeat="0.8 0.8", texuniform="true",
                  reflectance="0.0")  # fmt: skip
    for name in ("trunk", "hip", "thigh", "thigh_mirror", "calf"):
        ET.SubElement(asset, "mesh", name=f"b1_{name}", file=str(B1_MESHES / f"{name}.obj"))
    worldbody = ET.SubElement(root, "worldbody")
    ET.SubElement(worldbody, "light", name="sun", directional="true", pos="0 0 10", dir="-0.25 -0.3 -1",
                  diffuse="0.5 0.5 0.48", castshadow="true")  # fmt: skip
    for i, (x, y) in enumerate(((-4, -2.5), (-4, 2.5), (4, -2.5), (4, 2.5))):
        ET.SubElement(worldbody, "light", name=f"ceiling_{i}", pos=f"{x} {y} 2.5", dir="0 0 -1",
                      diffuse="0.22 0.21 0.2", castshadow="false", attenuation="1 0 0.03", cutoff="160")  # fmt: skip
    ET.SubElement(worldbody, "geom", name="floor", type="plane", size=f"{ROOM_X / 2 + 1} {ROOM_Y / 2 + 1} 0.05",
                  material="floor", contype="0", conaffinity="0", group="0")  # fmt: skip
    for i, (x0, y0, x1, y1) in enumerate(WALLS):
        length = math.hypot(x1 - x0, y1 - y0) + WALL_T
        yaw = math.degrees(math.atan2(y1 - y0, x1 - x0))
        ET.SubElement(worldbody, "geom", name=f"wall_{i}", type="box",
                      size=f"{length / 2:.3f} {WALL_T / 2} {WALL_H / 2}",
                      pos=f"{(x0 + x1) / 2} {(y0 + y1) / 2} {WALL_H / 2}", quat=_quat_z(yaw),
                      rgba="0.9 0.89 0.86 1", contype="0", conaffinity="0", group="0")  # fmt: skip
    office = _office_555() if with_furniture else None
    if office is not None:
        kits = load_kits(office, furniture_kinds())
        for mesh, file in sorted({m: f for kit in kits.values() for m, f in kit.meshes.items()}.items()):
            ET.SubElement(asset, "mesh", name=mesh, file=file)
        for i, (kind, x, y, yaw) in enumerate(FURNITURE):
            kit = kits.get(kind)
            if kit is None:
                continue
            body = ET.SubElement(worldbody, "body", name=f"{kind}_{i}", pos=f"{x} {y} 0", quat=_quat_z(yaw))
            for geom in kit.geoms:
                ET.SubElement(body, "geom", **geom, group="0", contype="0", conaffinity="0", mass="0")
            if kind in ("desk", "office_desk"):  # a monitor on each desk
                monitor = kits.get("monitor")
                if monitor is not None:
                    mon = ET.SubElement(body, "body", name=f"monitor_{i}", pos="0 0.15 0.76", quat=_quat_z(180))
                    for geom in monitor.geoms:
                        ET.SubElement(mon, "geom", **geom, group="0", contype="0", conaffinity="0", mass="0")
    _b1_body(worldbody)
    _person_body(worldbody)
    return ET.tostring(root, encoding="unicode")


def furniture_kinds() -> set[str]:
    return {kind for kind, *_ in FURNITURE} | {"monitor"}
