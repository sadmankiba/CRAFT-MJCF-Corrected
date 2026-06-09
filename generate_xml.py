"""Generate the CRAFT hand MJCF variants from shared hard-coded specs."""

from __future__ import annotations

import sys
import xml.etree.ElementTree as ET
from pathlib import Path

from craft_xml_specs import ALIASES, FINGERS, MESH_FILES, SCALE, VARIANTS, LinkSpec


RGBA_VISIBLE = "0.54 0.55 0.55 1"
RGBA_COLLISION = "0.54 0.55 0.55 0"
XYAXES = "1 0 0 0 0 1"
TIP_SITE = {"pos": "0 -0.012 -0.015", "size": "0.001"}


def elem(parent: ET.Element, tag: str, **attrs: str) -> ET.Element:
    return ET.SubElement(parent, tag, {key: value for key, value in attrs.items() if value is not None})


def add_standalone_scene(root: ET.Element) -> None:
    visual = elem(root, "visual")
    elem(visual, "global", offwidth="1920", offheight="1080")
    elem(visual, "quality", shadowsize="0", offsamples="8")
    elem(visual, "map", znear="0.001", zfar="10")


def add_defaults(root: ET.Element, variant: dict) -> None:
    default = elem(root, "default")
    geom_attrs = {"type": "mesh", "xyaxes": XYAXES, "rgba": RGBA_VISIBLE}
    joint_attrs = {"armature": "0.01"}
    if variant["robosuite"]:
        geom_attrs.update(contype="0", conaffinity="0", group="1")
        joint_attrs.update(variant["joint_defaults"])
    elem(default, "geom", **geom_attrs)
    elem(default, "joint", **joint_attrs)


def add_assets(root: ET.Element, variant: dict) -> None:
    asset = elem(root, "asset")
    if variant["scene"]:
        elem(asset, "texture", name="grid", type="2d", builtin="checker", width="2048", height="2048", rgb1="0.1 0.2 0.3", rgb2="0.2 0.3 0.4")
        elem(asset, "material", name="grid", texture="grid", texrepeat="8 8", reflectance="0.2")
        elem(asset, "texture", name="tennis", type="2d", builtin="flat", width="512", height="512", rgb1="1.0 1.0 0.0", rgb2="1.0 1.0 0.0")
        elem(asset, "material", name="tennis", texture="tennis", texuniform="true", reflectance="0.05")

    prefix = "meshes_centered/" if variant["robosuite"] else ""
    for mesh_name, mesh_file in MESH_FILES.items():
        elem(asset, "mesh", name=mesh_name, file=f"{prefix}{mesh_file}", scale=SCALE)


def add_joint(parent: ET.Element, link: LinkSpec, range_attr: str) -> None:
    elem(
        parent,
        "joint",
        name=link.joint,
        pos=link.pos,
        axis=link.axis,
        limited="true",
        range=getattr(link, range_attr),
    )


def add_sdf_geom(parent: ET.Element, mesh: str, pos: str, group: str, rgba: str) -> None:
    elem(
        parent,
        "geom",
        mesh=mesh,
        type="sdf",
        pos=pos,
        group=group,
        contype="1" if group == "0" else "0",
        conaffinity="1" if group == "0" else "0",
        rgba=rgba,
        xyaxes=XYAXES,
    )


def add_finger(parent: ET.Element, links: tuple[LinkSpec, ...], range_attr: str, robosuite: bool) -> None:
    link = links[0]
    body = elem(parent, "body", name=link.body)
    add_joint(body, link, range_attr)

    if robosuite:
        add_sdf_geom(body, link.mesh, link.sdf_pos, "0", RGBA_COLLISION)
    else:
        elem(body, "geom", mesh=link.mesh)

    if len(links) > 1:
        add_finger(body, links[1:], range_attr, robosuite)

    if link.tip_site:
        elem(body, "site", name=link.tip_site, **TIP_SITE)
    if robosuite:
        add_sdf_geom(body, link.mesh, link.sdf_pos, "1", RGBA_VISIBLE)


def add_scene(world: ET.Element) -> None:
    elem(world, "light", pos="0.2 -0.1 0.05", dir="-0.73 0 -0.69", diffuse="1 1 1")
    elem(world, "geom", name="floor", type="plane", size="0.5 0.5 0.01", rgba="0.9 0.9 0.9 1", material="grid")
    elem(world, "camera", name="front", pos="0 -0.45 -0.3", xyaxes="1 0 0 0 -0.5 1")
    elem(world, "camera", name="top", pos="0 -0.05 0.3", xyaxes="1 0 0 0 -1 0")
    elem(world, "camera", name="side", pos="0.4 -0.1 -0.1", xyaxes="0 -1 0 0 0 1")


def add_standalone_hand(world: ET.Element, variant: dict) -> None:
    base = elem(world, "body", name="base")
    elem(base, "geom", mesh="base")
    for links in FINGERS.values():
        add_finger(base, links, variant["ranges"], robosuite=False)


def add_robosuite_hand(world: ET.Element, variant: dict) -> None:
    guide_alpha = "0" if not variant.get("show_integration_sites", True) else None
    base = elem(
        world,
        "body",
        name="base",
        pos="0 0 0",
        quat=variant.get("base_quat", "0.00012526 0.95966156 0.00042753 -0.28115742"),
    )
    elem(base, "site", name="ft_frame", pos="0 0 0", size="0.01", rgba="1 0 0 0", type="sphere", group="1")
    elem(base, "inertial", diaginertia="0 0 0", mass="0", pos="0 0 0")

    eef = elem(base, "body", name="eef", pos="0 0 0.097")
    elem(eef, "site", name="grip_site", pos="0 0 0", size="0.01", rgba=f"1 0 0 {guide_alpha or '0.5'}", type="sphere", group="1")
    elem(eef, "site", name="ee_x", pos="0.1 0 0", size="0.005 0.1", quat="0.707105 0 0.707108 0", rgba="1 0 0 0", type="cylinder", group="1")
    elem(eef, "site", name="ee_y", pos="0 0.1 0", size="0.005 0.1", quat="0.707105 0.707108 0 0", rgba="0 1 0 0", type="cylinder", group="1")
    elem(eef, "site", name="ee_z", pos="0 0 0.1", size="0.005 0.1", quat="1 0 0 0", rgba="0 0 1 0", type="cylinder", group="1")
    elem(eef, "site", name="grip_site_cylinder", pos="0 0 0", size="0.005 10", rgba=f"0 1 0 {guide_alpha or '0.3'}", type="cylinder", group="1")

    palm = elem(base, "body", name="palm", pos="0 0 0", axisangle="1 0 0 0")
    fingers = elem(palm, "body", name="fingers", pos="0 0 0", axisangle="1 0 0 0")
    for links in FINGERS.values():
        add_finger(fingers, links, variant["ranges"], robosuite=True)

    base_geom = {"mesh": "base", "type": "sdf", "pos": "0.0226558 -0.0771891 0.0311755", "quat": "0.70710678 0.70710678 0 0"}
    elem(palm, "geom", **base_geom, group="0", contype="1", conaffinity="1", rgba=RGBA_COLLISION)
    elem(palm, "geom", **base_geom, group="1", contype="0", conaffinity="0", rgba=RGBA_VISIBLE)


def add_contact(root: ET.Element, robosuite: bool) -> None:
    contact = elem(root, "contact")
    palm_body = "palm" if robosuite else "base"
    for links in FINGERS.values():
        previous = palm_body
        for link in links:
            elem(contact, "exclude", body1=previous, body2=link.body)
            previous = link.body


def add_equality(root: ET.Element) -> None:
    equality = elem(root, "equality")
    for finger in ("index", "middle", "ring", "pinky", "thumb"):
        elem(equality, "joint", joint1=f"{finger}_3", joint2=f"{finger}_4", polycoef="0 1 0 0 0")


def add_actuators(root: ET.Element, variant: dict) -> None:
    actuator = elem(root, "actuator")
    for links in FINGERS.values():
        for link in links[:3]:
            spec = variant["actuators"][link.joint]
            elem(actuator, "position", name=link.joint, joint=link.joint, ctrllimited="true", **spec)


def build_tree(variant_name: str) -> ET.Element:
    variant = VARIANTS[variant_name]
    root = ET.Element("mujoco", {"model": variant["model"]})
    elem(
        root,
        "compiler",
        angle=variant["angle"],
        meshdir=variant["meshdir"],
        inertiagrouprange=variant.get("inertiagrouprange"),
    )
    if variant["scene"]:
        add_standalone_scene(root)
    add_defaults(root, variant)
    if variant["robosuite"]:
        elem(root, "option", sdf_iterations="5", sdf_initpoints="20")
    add_assets(root, variant)
    world = elem(root, "worldbody")
    if variant["scene"]:
        add_scene(world)
    if variant["robosuite"]:
        add_robosuite_hand(world, variant)
    else:
        add_standalone_hand(world, variant)
    add_contact(root, variant["robosuite"])
    add_equality(root)
    add_actuators(root, variant)
    if variant["robosuite"]:
        sensor = elem(root, "sensor")
        elem(sensor, "force", name="force_ee", site="ft_frame")
        elem(sensor, "torque", name="torque_ee", site="ft_frame")
    return root


def build_xml(variant_name: str) -> str:
    variant = VARIANTS[variant_name]
    root = build_tree(variant_name)
    ET.indent(root, space="    ")
    xml = ET.tostring(root, encoding="unicode", short_empty_elements=True)
    if comment := variant.get("comment"):
        xml = f"<!--\n{comment}\n-->\n{xml}"
    return xml + "\n"


def normalize_variant(name: str) -> str:
    name = name.strip()
    name = ALIASES.get(name, name)
    if name not in VARIANTS:
        valid = "|".join(VARIANTS)
        raise SystemExit(f"Usage: python generate_xml.py {{{valid}}}")
    return name


def main(argv: list[str]) -> int:
    if len(argv) != 2:
        valid = "|".join(VARIANTS)
        raise SystemExit(f"Usage: python generate_xml.py {{{valid}}}")
    variant_name = normalize_variant(argv[1])
    output = Path(VARIANTS[variant_name]["output"])
    output.write_text(build_xml(variant_name))
    print(f"Wrote {output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
