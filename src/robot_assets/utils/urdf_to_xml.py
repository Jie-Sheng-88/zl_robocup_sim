#!/usr/bin/env python3
"""URDF -> MuJoCo XML generation script (see the "generated XML" section of description/URDF_SPEC.md).

Based on the native URDF import of mujoco.MjSpec.from_string (mjXURDF), it automatically fills in what the official compile is missing:
1. Floating base: freejoint + initial base height + root link inertia synthesis (the importer drops the root link's inertial)
2. Physics parameters: default section (damping/armature/frictionloss) + per-joint rules (fnmatch pattern)
3. Actuators: one motor per non-free joint ({joint}_motor + ctrlrange, a hard convention of header_generator)
4. imu site + the sensor trio (gyro/framequat/accelerometer)
5. Ground/lights/skybox/material templates
6. Extension points for hand-made content: collision_rgba override, extras raw MJCF fragment injection (cameras, etc.)

Parameters come from each model's YAML config (description/<model>/urdf_to_xml.yaml; built-in defaults when absent).

Usage:
    python3 urdf_to_xml.py [options] [urdf_path ...]
      urdf_path ...  default = the model URDFs registered in urdf_reformat.KNOWN
      -c/--config    specify the YAML config (default <model dir>/urdf_to_xml.yaml)
      -o/--output    override the output path (default <model dir>/xml/<robot name>_generated.xml)
      --final        generate the final file <model>/xml/<robot name>.xml = automatic result + hand-made patches
      --check        generate in memory + compile check only, write nothing
      -v/--verbose   print each joint's final parameters, joints matching no rule, missing meshes and other details
"""
import argparse
import fnmatch
import os
import sys

import mujoco
import numpy as np
import yaml
from lxml import etree

from urdf_reformat import KNOWN

# ---------------------------------------------------------------------------
# Built-in default config (t4_std style; each model can override any field with YAML)
# ---------------------------------------------------------------------------
BUILTIN_DEFAULTS = {
    "model_name": None,             # <mujoco model=...>, default = URDF robot name
    "meshdir": "../meshes/",        # compiler meshdir of the output XML (written back only when the URDF has a meshdir)
    "freejoint": {"body": None,     # base body, default = URDF root link name
                  "pos": "0 0 0.5"},  # initial base pose
    # Global sim timestep defaults to 1 ms; each model YAML's option is deep-merged with this dict
    # (e.g. when D015 only sets cone/impratio/gravity, timestep is still kept).
    "option": {"timestep": 0.001},  # e.g. {cone: pyramidal, impratio: 5}
    "size": {"njmax": 500, "nconmax": 1000},
    "default": {"joint": {"damping": 0.05, "armature": 0.01, "frictionloss": 0.1}},
    "joints": [],                   # [{pattern, armature, actuatorfrcrange, damping, frictionloss}]
    "motors": {"enabled": True, "include": ["*"], "exclude": [], "gear": 1,
               "ctrlrange": "frcrange",   # frcrange|effort|<number>|"-a b"
               "ctrllimited": True, "rules": [], "order": []},
    "sensors": {"enabled": True, "site": "imu",
                "gyro": {"name": "base_ang_vel", "noise": 0.005, "cutoff": 34.9},
                "framequat": {"name": "base_rotation", "noise": 0.001},
                "accelerometer": {"name": "base_acc", "noise": 0.005}},
    "ground": {"enabled": True,
               "texture": {"name": "texplane", "type": "2d", "builtin": "checker",
                           "width": 512, "height": 512, "rgb1": "0.2 0.3 0.4",
                           "rgb2": "0.1 0.15 0.2", "mark": "cross", "markrgb": "0.8 0.8 0.8"},
               "material": {"name": "matplane", "texture": "texplane",
                            "reflectance": 0.3, "texrepeat": "1 1", "texuniform": "true"},
               "skybox": {"type": "skybox", "builtin": "gradient", "rgb1": "0.3 0.5 0.7",
                          "rgb2": "0 0 0", "width": 512, "height": 512},
               "geom": {"name": "ground", "type": "plane", "pos": "0 0 0",
                        "size": "0 0 1", "material": "matplane", "condim": 1},
               "lights": [{"directional": "true", "diffuse": ".4 .4 .4",
                           "specular": "0.1 0.1 0.1", "pos": "0 0 5.0",
                           "dir": "0 0 -1", "castshadow": "false"},
                          {"directional": "true", "diffuse": ".6 .6 .6",
                           "specular": "0.2 0.2 0.2", "pos": "0 0 4",
                            "dir": "0 0 -1", "castshadow": "false"}]},
    "visuals": {"strip_content_type": True,   # strip content_type from asset meshes
                "collision_rgba": None},      # override for non-mesh geoms without a contype attribute
    "imu_site": {"body": None, "pos": "0 0 0",  # pos may be "urdf:imu" (take the origin of the URDF imu joint)
                 "size": 0.01},
    "extras": [],                   # legacy config compatibility: equivalent to a patches append operation
    "patches": [],                  # hand-made patches, applied only in --final mode: [{op, xpath, ...}]
    "validate": {"strict": True},   # set false for structurally modified models (renamed/passivated joints) to skip the set assertions
    # All-capsule collision bodies: when enabled, remove all old collision geoms under the robot bodies and add capsules per links;
    # links: {link name: [{fromto: "x1 y1 z1 x2 y2 z2", size: radius}, ...]} (link-local coordinates, meters)
    "collisions": {"enabled": False, "remove_existing": True, "exclude_adjacent": True,
                   "exclude_distance": 0,   # additionally exclude body pairs with kinematic-chain distance <= N (0 = disabled)
                   "center_limb_distance": 3,  # center axis <-> limbs: only exclude the first N levels within the chain (shoulder/hip pitch, roll)
                   "exclude_pairs": [],     # additional explicitly excluded [link1, link2] pairs
                   "group": 3, "rgba": "1 0.3 0.3 0.35", "links": {}},
}

# Canonical order of top-level elements (MJCF schema)
TOP_ORDER = ["compiler", "option", "size", "custom", "default", "asset", "worldbody",
             "actuator", "sensor", "keyframe", "contact", "visual", "statistic",
             "tendon", "equality", "extension"]

PARSER = etree.XMLParser(remove_blank_text=True)


# ---------------------------------------------------------------------------
# General utilities
# ---------------------------------------------------------------------------
def fmt_val(v):
    if isinstance(v, bool):
        return "true" if v else "false"
    return str(v)


def strify(d):
    return {k: fmt_val(v) for k, v in d.items() if v is not None}


def deep_merge(base, override, append_keys=("patches",)):
    out = dict(base)
    for k, v in override.items():
        if v is None and k in append_keys:
            continue                     # an empty patches: (only comments left) does not override the inherited patch list
        if isinstance(v, list) and k in append_keys and isinstance(out.get(k), list):
            out[k] = out[k] + v          # patches accumulate (incremental patches along the extends chain)
        elif isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = deep_merge(out[k], v)
        else:
            out[k] = v
    return out


def load_config(path):
    """Load a YAML config, supporting recursive deep merge via extends; returns {} if the file does not exist."""
    if not path or not os.path.exists(path):
        return {}
    with open(path) as f:
        cfg = yaml.safe_load(f) or {}
    ext = cfg.pop("extends", None)
    if ext:
        ext_path = os.path.normpath(os.path.join(os.path.dirname(path), ext))
        if not os.path.exists(ext_path):
            raise SystemExit(f"extends 指向的配置不存在: {ext} ({ext_path})")
        cfg = deep_merge(load_config(ext_path), cfg)
    return cfg


def norm_range(v):
    """Number -> symmetric range "-v v"; string -> unchanged."""
    if isinstance(v, (int, float)):
        return f"-{v} {v}"
    return str(v)


def fmt_ctrlrange(s):
    """Keep .0 on integer values of motor ctrlrange (matching how motors are written in hand-written XML)."""
    out = []
    for t in s.split():
        try:
            f = float(t)
        except ValueError:
            out.append(t)
            continue
        out.append(f"{f:.1f}" if f.is_integer() else t)
    return " ".join(out)


# ---------------------------------------------------------------------------
# Import layer
# ---------------------------------------------------------------------------
def import_urdf(urdf_path):
    """Parse the URDF and call MuJoCo's native import; returns the MJCF text and URDF-side info."""
    text = open(urdf_path).read()
    root = etree.fromstring(text.encode(), PARSER)
    if root.tag != "robot":
        raise SystemExit(f"{urdf_path}: 根元素不是 <robot>")
    robot_name = root.get("name")

    # URDF-side info: effort dict / root link / imu origin / mesh set
    links = {l.get("name"): l for l in root.findall("link")}
    child_names = {j.find("child").get("link") for j in root.findall("joint")}
    root_names = [n for n in links if n not in child_names]
    efforts = {}
    imu_origin = None
    for j in root.findall("joint"):
        if j.get("name") == "imu":
            o = j.find("origin")
            imu_origin = o.get("xyz") if o is not None else "0 0 0"
        if j.get("type") != "fixed":
            lim = j.find("limit")
            if lim is not None and lim.get("effort"):
                efforts[j.get("name")] = float(lim.get("effort"))
    urdf_meshes = {os.path.splitext(os.path.basename(m.get("filename")))[0]
                   for m in root.iter("mesh")}

    # Joint topology (parent, child, type, origin_xyz, origin_rpy), used for root inertia synthesis
    joints = []
    for j in root.findall("joint"):
        pa, ch = j.find("parent"), j.find("child")
        if pa is None or ch is None:
            continue
        joints.append((pa.get("link"), ch.get("link"), j.get("type"),
                       *_origin_xyz_rpy(j)))

    # meshdir relative paths are resolved against cwd and meshes are loaded immediately on import -> temporarily replace with absolute paths
    comp = root.find("mujoco/compiler")
    meshdir_rel = comp.get("meshdir") if comp is not None else None
    if meshdir_rel:
        meshdir_abs = os.path.normpath(
            os.path.join(os.path.dirname(os.path.abspath(urdf_path)), meshdir_rel))
        text = text.replace(f'meshdir="{meshdir_rel}"', f'meshdir="{meshdir_abs}"')

    try:
        spec = mujoco.MjSpec.from_string(text)
    except Exception as e:
        raise SystemExit(f"URDF 导入失败 {urdf_path}: {e}")
    xml_text = spec.to_xml()
    return {"robot_name": robot_name, "root_names": root_names, "root_link": links,
            "efforts": efforts, "imu_origin": imu_origin, "urdf_meshes": urdf_meshes,
            "joints": joints, "meshdir_rel": meshdir_rel, "xml_text": xml_text}


# ---------------------------------------------------------------------------
# Post-processing steps
# ---------------------------------------------------------------------------
def clean_tree(root, cfg, urdf_meshes):
    """Write back meshdir as a relative value, strip content_type, warn about missing meshes."""
    comp = root.find("compiler")
    if comp is not None and cfg["meshdir"] and root.xpath(".//asset/mesh"):
        comp.set("meshdir", cfg["meshdir"])
    elif comp is not None:
        comp.attrib.pop("meshdir", None)  # don't write meshdir when there are no mesh assets
    if cfg["visuals"]["strip_content_type"]:
        for m in root.xpath(".//asset/mesh"):
            m.attrib.pop("content_type", None)
    asset_meshes = {m.get("name") for m in root.xpath(".//asset/mesh")}
    missing = sorted(urdf_meshes - asset_meshes)
    return missing


def add_default_option_size(root, cfg):
    """Insert default/option/size in schema order (the final order is guaranteed by sort_top)."""
    if cfg.get("default"):
        d = etree.Element("default")
        jd = cfg["default"].get("joint")
        if jd:
            d.append(etree.Element("joint", strify(jd)))
        root.insert(0, d)
    if cfg.get("option"):
        root.insert(0, etree.Element("option", strify(cfg["option"])))
    if cfg.get("size"):
        root.insert(0, etree.Element("size", strify(cfg["size"])))


def synthesize_inertial(link):
    """Synthesize <inertial> from the URDF root link (fullinertia without quat; rpy folded into the matrix)."""
    inert = link.find("inertial")
    if inert is None:
        return None
    o = inert.find("origin")
    xyz = o.get("xyz") if o is not None else "0 0 0"
    rpy = [float(x) for x in (o.get("rpy") if o is not None else "0 0 0").split()]
    mass = float(inert.find("mass").get("value"))
    ia = inert.find("inertia")
    i = np.array([[float(ia.get("ixx")), float(ia.get("ixy")), float(ia.get("ixz"))],
                  [float(ia.get("ixy")), float(ia.get("iyy")), float(ia.get("iyz"))],
                  [float(ia.get("ixz")), float(ia.get("iyz")), float(ia.get("izz"))]])
    if any(rpy):
        q = np.zeros(4)
        rm = np.zeros(9)
        mujoco.mju_euler2Quat(q, np.array(rpy), "xyz")
        mujoco.mju_quat2Mat(rm, q)
        r = rm.reshape(3, 3)
        i = r.T @ i @ r
    full = f"{i[0, 0]:.9g} {i[1, 1]:.9g} {i[2, 2]:.9g} {i[0, 1]:.9g} {i[0, 2]:.9g} {i[1, 2]:.9g}"
    return etree.Element("inertial", {"pos": xyz, "mass": str(mass), "fullinertia": full})


def _origin_xyz_rpy(elem):
    """<origin> of a URDF element (joint/inertial) -> (xyz[3], rpy[3])."""
    o = elem.find("origin") if elem is not None else None
    xyz = [float(x) for x in (o.get("xyz") if o is not None else "0 0 0").split()]
    rpy = [float(x) for x in (o.get("rpy") if o is not None else "0 0 0").split()]
    return xyz, rpy


def _rpy_matrix(rpy):
    """URDF rpy (fixed axes xyz) -> 3x3 rotation matrix."""
    if not any(rpy):
        return np.eye(3)
    q = np.zeros(4)
    rm = np.zeros(9)
    mujoco.mju_euler2Quat(q, np.array(rpy), "xyz")
    mujoco.mju_quat2Mat(rm, q)
    return rm.reshape(3, 3)


def _link_inertial_parts(link):
    """URDF link -> (mass, com[3], I[3x3] (link frame)); returns None when there is no <inertial>."""
    inert = link.find("inertial")
    if inert is None:
        return None
    c, rpy = _origin_xyz_rpy(inert)
    R = _rpy_matrix(rpy)
    mass = float(inert.find("mass").get("value"))
    ia = inert.find("inertia")
    I = np.array([[float(ia.get("ixx")), float(ia.get("ixy")), float(ia.get("ixz"))],
                  [float(ia.get("ixy")), float(ia.get("iyy")), float(ia.get("iyz"))],
                  [float(ia.get("ixz")), float(ia.get("iyz")), float(ia.get("izz"))]])
    if not np.allclose(R, np.eye(3)):
        I = R.T @ I @ R
    return mass, np.array(c), I


def synthesize_root_inertial(links, joints, root_name):
    """Root link + all child links along fixed joint chains -> synthesized <inertial> (root link frame).

    MuJoCo's URDF importer does not create a body for the root link, so the inertia of the fixed child chain on the root link is dropped;
    here mass/CoM/inertia are merged recursively along fixed joints (including the parallel axis theorem) so physical quantities are conserved.
    """
    fixed = {}
    for pa, ch, ty, xyz, rpy in joints:
        if ty == "fixed":
            fixed.setdefault(pa, []).append((ch, xyz, rpy))

    parts = []  # (mass, com_in_root, I_in_root)

    def walk(name, R, p):
        link = links.get(name)
        if link is not None:
            v = _link_inertial_parts(link)
            if v is not None:
                m, c, I = v
                parts.append((m, p + R @ c, R @ I @ R.T))
        for ch, xyz, rpy in fixed.get(name, []):
            walk(ch, R @ _rpy_matrix(rpy), p + R @ np.asarray(xyz, float))

    walk(root_name, np.eye(3), np.zeros(3))
    if not parts:
        return None

    M = sum(m for m, _, _ in parts)
    C = sum(m * c for m, c, _ in parts) / M
    I = np.zeros((3, 3))
    for m, c, Ic in parts:
        d = c - C
        I += Ic + m * ((d @ d) * np.eye(3) - np.outer(d, d))
    full = f"{I[0, 0]:.9g} {I[1, 1]:.9g} {I[2, 2]:.9g} {I[0, 1]:.9g} {I[0, 2]:.9g} {I[1, 2]:.9g}"
    return etree.Element("inertial", {"pos": " ".join(f"{x:.9g}" for x in C),
                                      "mass": f"{M:.9g}", "fullinertia": full})


def add_freejoint_base(root, cfg, info):
    """Floating base: the importer does not create a root link body (its geoms hang directly on worldbody);
    create a new base body wrapping all children of worldbody, and insert the freejoint/synthesized inertia/imu site."""
    base_name = cfg["freejoint"]["body"] or info["root_names"][0]
    if len(info["root_names"]) > 1:
        print(f"警告: URDF 有多个根连杆 {info['root_names']}，仅 '{base_name}' 作为浮动基")
    world = root.find("worldbody")
    body = etree.Element("body", {"name": base_name, "pos": cfg["freejoint"]["pos"]})
    for child in list(world):
        world.remove(child)
        body.append(child)
    world.insert(0, body)

    body.insert(0, etree.Element("joint", {"type": "free"}))
    if base_name in info["root_link"]:
        inert = synthesize_root_inertial(info["root_link"], info["joints"], base_name)
        if inert is not None:
            body.insert(1, inert)
        else:
            print(f"警告: 根连杆 '{base_name}' 无 <inertial>，模型可能无法编译")

    pos = cfg["imu_site"]["pos"]
    if pos == "urdf:imu":
        pos = info["imu_origin"] or "0 0 0"
    body.insert(2, etree.Element("site", {"name": cfg["sensors"]["site"],
                                          "size": fmt_val(cfg["imu_site"]["size"]),
                                          "pos": pos}))


def apply_joint_rules(root, rules, verbose):
    """Per-joint fnmatch rules (the first match in order takes effect); returns the list of joints matching no rule."""
    joints = root.xpath(".//worldbody//joint[@name]")
    unmatched = []
    for j in joints:
        name = j.get("name")
        for rule in rules:
            if fnmatch.fnmatchcase(name, rule["pattern"]):
                for k in ("armature", "damping", "frictionloss"):
                    if rule.get(k) is not None:
                        j.set(k, fmt_val(rule[k]))
                fr = rule.get("actuatorfrcrange")
                if fr is not None:
                    j.set("actuatorfrcrange", norm_range(fr))
                break
        else:
            unmatched.append(name)
    if verbose and unmatched:
        print(f"  [verbose] 未命中任何关节规则的关节: {', '.join(unmatched) or '(无)'}")
    return unmatched


def resolve_ctrlrange(name, joint_el, mc, efforts):
    for rule in mc["rules"]:
        if fnmatch.fnmatchcase(name, rule["pattern"]) and rule.get("ctrlrange") is not None:
            return norm_range(rule["ctrlrange"])
    s = mc["ctrlrange"]
    if isinstance(s, str):
        if s == "frcrange":
            fr = joint_el.get("actuatorfrcrange")
            return fr if fr else "-1 1"
        if s == "effort":
            e = efforts.get(name)
            return f"-{e} {e}" if e is not None else "-1 1"
        return s
    return norm_range(s)


def add_motors(root, cfg, efforts):
    """One motor per non-free joint (default document order = URDF joint order; adjustable via motors.order)."""
    mc = cfg["motors"]
    if not mc["enabled"]:
        return []
    joints = root.xpath(".//worldbody//joint[@name]")
    act = root.find("actuator")
    if act is None:
        act = etree.Element("actuator")
        root.append(act)
    made = []                      # [(joint name, motor attributes)], collected in document order first
    for j in joints:
        name = j.get("name")
        if not any(fnmatch.fnmatchcase(name, p) for p in mc["include"]):
            continue
        if any(fnmatch.fnmatchcase(name, p) for p in mc["exclude"]):
            continue
        attrs = {"name": f"{name}_motor", "joint": name,
                 "ctrlrange": fmt_ctrlrange(resolve_ctrlrange(name, j, mc, efforts))}
        if mc["ctrllimited"]:
            attrs["ctrllimited"] = "true"
        gear = mc["gear"]
        for rule in mc["rules"]:
            if fnmatch.fnmatchcase(name, rule["pattern"]) and rule.get("gear") is not None:
                gear = rule["gear"]
                break
        if gear != 1:
            attrs["gear"] = fmt_val(gear)
        made.append((name, attrs))
    order = mc.get("order") or []
    if order:
        def rank(item):
            for i, p in enumerate(order):
                if fnmatch.fnmatchcase(item[0], p):
                    return i
            return len(order)
        made.sort(key=rank)        # stable sort: document order kept within groups, unmatched group at the end
    for name, attrs in made:
        act.append(etree.Element("motor", attrs))
    return [n for n, _ in made]


def add_sensors(root, cfg):
    """Sensor trio attached to the imu site (one of each type, header_generator convention)."""
    sc = cfg["sensors"]
    if not sc["enabled"]:
        return
    s = etree.Element("sensor")
    root.append(s)
    s.append(etree.Element("gyro", strify({"name": sc["gyro"]["name"],
                                           "site": sc["site"], **{k: v for k, v in sc["gyro"].items()
                                                                  if k != "name"}})))
    s.append(etree.Element("framequat", strify({"name": sc["framequat"]["name"],
                                                "objtype": "site", "objname": sc["site"],
                                                **{k: v for k, v in sc["framequat"].items()
                                                   if k != "name"}})))
    s.append(etree.Element("accelerometer", strify({"name": sc["accelerometer"]["name"],
                                                    "site": sc["site"],
                                                    **{k: v for k, v in sc["accelerometer"].items()
                                                       if k != "name"}})))


def add_ground(root, cfg):
    """Ground/lights/skybox/material templates (ground and lights hang directly on worldbody, at the same level as the base body)."""
    gc = cfg["ground"]
    if not gc.get("enabled", True):
        return
    asset = root.find("asset")
    if asset is None:
        asset = etree.Element("asset")
        root.append(asset)
    if gc.get("skybox"):
        asset.append(etree.Element("texture", strify(gc["skybox"])))
    if gc.get("texture"):
        asset.append(etree.Element("texture", strify(gc["texture"])))
    if gc.get("material"):
        asset.append(etree.Element("material", strify(gc["material"])))
    world = root.find("worldbody")
    for light in gc.get("lights") or []:
        world.append(etree.Element("light", strify(light)))
    world.append(etree.Element("geom", strify(gc["geom"])))


def apply_visuals(root, cfg):
    rgba = cfg["visuals"].get("collision_rgba")
    if not rgba:
        return 0
    n = 0
    for g in root.xpath(".//worldbody/body//geom"):
        if "contype" not in g.attrib and "mesh" not in g.attrib:
            g.set("rgba", rgba)
            n += 1
    return n


def apply_patches(root, cfg):
    """Hand-made patches (applied only in --final mode, so *_generated.xml stays a purely automatic result).

    patches: [{op, xpath, ...}], executed in order; op ∈
      append  append an xml fragment at the end of the matched element (i.e. the former extras, backward compatible)
      insert  insert an xml fragment at the insert-th child of the matched element
      remove  remove all matched elements
      set     overwrite attributes of the matched elements (set: {attr: value})
    """
    items = list(cfg.get("patches") or [])
    items += [dict(e, op="append") for e in cfg.get("extras") or []]  # compatibility with the old extras
    n = 0
    for item in items:
        op = item.get("op", "append")
        xp = item["xpath"]
        if xp.startswith("mujoco/"):  # the path is evaluated relative to the <mujoco> root element; strip the redundant prefix
            xp = xp[len("mujoco/"):]
        targets = root.xpath(xp)
        if op == "remove":
            for t in targets:
                t.getparent().remove(t)
            n += len(targets)
            if not targets:
                print(f"警告: patches remove 未命中: {xp}")
            continue
        if len(targets) != 1:
            print(f"警告: patches {op} 命中 {len(targets)} 个节点（应为 1）: {xp}，跳过")
            continue
        t = targets[0]
        if op == "set":
            for k, v in item["set"].items():
                t.set(k, fmt_val(v))
        else:
            frag = etree.fromstring(f"<tmp>{item.get('xml') or item.get('append')}</tmp>".encode(),
                                    PARSER)
            if op == "insert":
                idx = int(item.get("insert", 0))
                for i, e in enumerate(frag):
                    t.insert(idx + i, e)
            else:
                for e in frag:
                    t.append(e)
        n += 1
    return n


def apply_collisions(root, cfg, info):
    """All-capsule collision bodies: remove the old collision geoms under the robot bodies and add capsules per the config.

    Link coordinates (fromto) in the config are transformed along fixed joint chains into the actual body frame,
    so the same config can cover both the "head is revolute" and the "head folded as fixed" variants.
    Returns (number of old geoms removed, number of capsules added).
    """
    c = cfg.get("collisions") or {}
    if not c.get("enabled"):
        return 0, 0

    body_els = {b.get("name"): b for b in root.xpath(".//worldbody//body")}
    fixed_parent = {ch: (pa, xyz, rpy) for pa, ch, ty, xyz, rpy in info["joints"]
                    if ty == "fixed"}

    def resolve(link):
        """Link name -> (actual body name, R, p), such that x_body = p + R @ x_link."""
        R, p, cur = np.eye(3), np.zeros(3), link
        for _ in range(64):
            if cur in body_els:
                return cur, R, p
            if cur not in fixed_parent:
                return None, R, p
            pa, xyz, rpy = fixed_parent[cur]
            Rj = _rpy_matrix(rpy)
            p = np.asarray(xyz, float) + Rj @ p
            R = Rj @ R
            cur = pa
        return None, R, p

    # Set of the robot's actual bodies (including ancestors after fixed folding)
    robot_bodies = set()
    for link in info["root_link"]:
        b, _, _ = resolve(link)
        if b:
            robot_bodies.add(b)

    # 1) Remove the old collision geoms under the robot bodies
    removed = 0
    if c.get("remove_existing", True):
        for bname in robot_bodies:
            body = body_els.get(bname)
            if body is None:
                continue
            for g in list(body.findall("geom")):
                if g.get("contype") != "0" or g.get("conaffinity") != "0":
                    body.remove(g)
                    removed += 1

    # 2) Add capsules
    added = 0
    for link, caps in (c.get("links") or {}).items():
        bname, R, p = resolve(link)
        if bname is None:
            print(f"警告: collisions 找不到目标 body: {link}")
            continue
        body = body_els[bname]
        for i, cap in enumerate(caps):
            v = [float(x) for x in str(cap["fromto"]).split()]
            if len(v) != 6:
                raise SystemExit(f"collisions/{link}: fromto 需要 6 个数，得到 {cap['fromto']!r}")
            p0 = p + R @ np.array(v[:3])
            p1 = p + R @ np.array(v[3:])
            body.append(etree.Element("geom", {
                "name": f"{link}_collision_{i}",
                "type": "capsule",
                "fromto": " ".join(f"{x:.6g}" for x in np.r_[p0, p1]),
                "size": fmt_val(cap["size"]),
                "density": "0",
                "group": fmt_val(c.get("group", 3)),
                "rgba": str(c.get("rgba", "1 0.3 0.3 0.35")),
            }))
            added += 1

    # 3) Self-collision exclusion
    if c.get("exclude_adjacent", True) or c.get("exclude_distance") or c.get("exclude_pairs"):
        contact = root.find("contact")
        if contact is None:
            contact = etree.Element("contact")
            root.append(contact)
        seen = set()

        def add_exclude(b1, b2):
            if not b1 or not b2 or b1 == b2:
                return
            key = tuple(sorted((b1, b2)))
            if key in seen:
                return
            seen.add(key)
            etree.SubElement(contact, "exclude", {"body1": b1, "body2": b2})

        # 3a) Joint parent-child pairs are always excluded
        if c.get("exclude_adjacent", True):
            for pa, ch, ty, xyz, rpy in info["joints"]:
                if ty == "free":
                    continue
                b1, _, _ = resolve(pa)
                b2, _, _ = resolve(ch)
                add_exclude(b1, b2)

        # Body graph and parent-child relations
        adj, body_parent = {}, {}
        for pa, ch, ty, xyz, rpy in info["joints"]:
            if ty == "free":
                continue
            b1, _, _ = resolve(pa)
            b2, _, _ = resolve(ch)
            if b1 and b2 and b1 != b2:
                adj.setdefault(b1, set()).add(b2)
                adj.setdefault(b2, set()).add(b1)
                body_parent[b2] = b1

        # Kinematic chain membership: left/right arm, left/right leg; everything else belongs to the center axis (torso/waist/head)
        ARM_ORDER = ["shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow",
                     "wrist_yaw", "wrist_pitch", "wrist_roll"]
        LEG_ORDER = ["hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_pitch",
                     "ankle_roll", "ankle_1", "ankle_2"]
        ARM, LEG = set(ARM_ORDER), set(LEG_ORDER)

        def split_side(b):
            for side in ("left", "right"):
                if b.startswith(side + "_"):
                    rest = b[len(side) + 1:]
                    if rest.endswith("_link"):
                        rest = rest[:-5]
                    return side, rest
            return None, b

        def chain_of(b):
            side, rest = split_side(b)
            if side and rest in ARM:
                return side + "_arm"
            if side and rest in LEG:
                return side + "_leg"
            return "center"

        def level_of(b):
            """Level of a link within its chain (1 = the first link directly attached to the torso/waist)."""
            side, rest = split_side(b)
            if side and rest in ARM_ORDER:
                return ARM_ORDER.index(rest) + 1
            if side and rest in LEG_ORDER:
                return LEG_ORDER.index(rest) + 1
            return None

        bodies = sorted(adj)
        # Precompute the shortest kinematic-chain distance for all body pairs
        dist_map = {}
        if c.get("exclude_distance"):
            for a in bodies:
                d = {a: 0}
                queue = [a]
                while queue:
                    x = queue.pop(0)
                    for y in adj.get(x, ()):
                        if y not in d:
                            d[y] = d[x] + 1
                            queue.append(y)
                dist_map[a] = d
        maxd = int(c.get("exclude_distance", 0) or 0)

        center_limb = int(c.get("center_limb_distance", 2) or 0)
        for i, a in enumerate(bodies):
            ca = chain_of(a)
            for b in bodies[i + 1:]:
                cb = chain_of(b)
                if ca != "center" and cb != "center" and ca != cb:
                    # Between different chains: only exclude the "same level" -- i.e. sibling links hanging directly under the same parent link
                    # (e.g. the first link of the left/right legs); deeper cross-chain collisions are kept, allowing real collisions.
                    if body_parent.get(a) is not None and body_parent.get(a) == body_parent.get(b):
                        add_exclude(a, b)
                elif ca == "center" or cb == "center":
                    if ca == cb:      # inside the center axis (torso/waist/head)
                        if maxd > 0 and dist_map.get(a, {}).get(b) is not None \
                                and dist_map[a][b] <= maxd:
                            add_exclude(a, b)
                    else:
                        # Center axis <-> limbs: only exclude the first few links close to the torso (shoulder/hip pitch, roll);
                        # outer ones (shoulder yaw, elbow, wrist, knee, ankle...) keep their collision with the torso.
                        limb = a if ca != "center" else b
                        lv = level_of(limb)
                        if lv is not None and lv <= center_limb:
                            add_exclude(a, b)
                else:
                    # Same limb chain: exclude by kinematic-chain distance
                    if maxd > 0 and dist_map.get(a, {}).get(b) is not None \
                            and dist_map[a][b] <= maxd:
                        add_exclude(a, b)

        # 3c) Explicitly specified body pairs (can override the rules above)
        for pair in (c.get("exclude_pairs") or []):
            if len(pair) == 2:
                b1, _, _ = resolve(pair[0])
                b2, _, _ = resolve(pair[1])
                add_exclude(b1, b2)

    return removed, added


def sort_top(root):
    rank = {t: i for i, t in enumerate(TOP_ORDER)}
    children = list(root)
    children.sort(key=lambda c: rank.get(c.tag, 100))
    root[:] = children


# ---------------------------------------------------------------------------
# Validation layer
# ---------------------------------------------------------------------------
def validate(text, model_dir, cfg, info, sensors_enabled):
    """Re-import + compile + structural assertions; returns a list of errors."""
    errors = []
    try:
        vtext = text
        if cfg["meshdir"]:
            # cfg's meshdir is resolved relative to the output file (xml/ directory)
            meshdir_abs = os.path.normpath(os.path.join(model_dir, "xml", cfg["meshdir"]))
            vtext = vtext.replace(f'meshdir="{cfg["meshdir"]}"', f'meshdir="{meshdir_abs}"')
        spec = mujoco.MjSpec.from_string(vtext)
        model = spec.compile()
    except Exception as e:
        return [f"编译失败: {e}"]

    revolute = set(info["efforts"])  # efforts only contains non-fixed joints
    named = set()
    for i in range(model.njnt):
        n = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, i)
        if n:
            named.add(n)
    if cfg["validate"]["strict"]:
        if named != revolute:
            errors.append(f"关节集合不一致: 缺 {sorted(revolute - named)}，多 {sorted(named - revolute)}")
        if model.nu != len(revolute):
            errors.append(f"motor 数 {model.nu} != 非 free 关节数 {len(revolute)}")
    if sensors_enabled and model.nsensordata != 10:
        errors.append(f"nsensordata = {model.nsensordata}（启用传感器时应为 10）")
    base_name = cfg["freejoint"]["body"] or info["root_names"][0]
    if base_name in info["root_link"]:
        bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, base_name)
        if bid >= 0:
            # Root link + child links along fixed joint chains (their inertia is dropped after the importer folds them, so it must be counted too)
            inert = synthesize_root_inertial(info["root_link"], info["joints"], base_name)
            if inert is not None:
                m = float(inert.get("mass"))
                if abs(model.body_mass[bid] - m) > 1e-6:
                    errors.append(f"基座质量 {model.body_mass[bid]} != URDF 根连杆(含 fixed 子链)质量 {m}")
    return errors


# ---------------------------------------------------------------------------
# Main flow
# ---------------------------------------------------------------------------
def process(urdf_path, args):
    urdf_dir = os.path.dirname(os.path.abspath(urdf_path))
    model_dir = os.path.dirname(urdf_dir)
    cfg_path = args.config or os.path.join(model_dir, "urdf_to_xml.yaml")
    cfg = deep_merge(BUILTIN_DEFAULTS, load_config(cfg_path))
    if not os.path.exists(cfg_path):
        print(f"提示: 未找到配置 {cfg_path}，使用内置默认值")

    info = import_urdf(urdf_path)
    root = etree.fromstring(info["xml_text"].encode(), PARSER)
    if cfg["model_name"]:
        root.set("model", cfg["model_name"])

    missing = clean_tree(root, cfg, info["urdf_meshes"])
    add_default_option_size(root, cfg)
    add_freejoint_base(root, cfg, info)
    unmatched = apply_joint_rules(root, cfg["joints"], args.verbose)
    motors = add_motors(root, cfg, info["efforts"])
    add_sensors(root, cfg)
    add_ground(root, cfg)
    n_rgba = apply_visuals(root, cfg)
    n_patch = apply_patches(root, cfg) if args.final else 0  # hand-made patches only go into the final file
    n_removed, n_added = apply_collisions(root, cfg, info) if args.final else (0, 0)
    sort_top(root)

    out_text = etree.tostring(root, pretty_print=True, encoding="unicode") + "\n"
    errors = validate(out_text, model_dir, cfg, info, cfg["sensors"]["enabled"])
    if errors:
        print(f"FAIL {urdf_path}（校验未通过）")
        for e in errors:
            print("  -", e)
        return False

    if args.output:
        out_path = args.output
    else:
        xml_dir = os.path.join(model_dir, "xml")
        if not os.path.isdir(xml_dir):
            raise SystemExit(f"输出目录不存在: {xml_dir}（不自动创建，请先建目录）")
        suffix = "" if args.final else "_generated"
        out_path = os.path.join(xml_dir, f"{info['robot_name']}{suffix}.xml")
    if not args.check:
        with open(out_path, "w") as f:
            f.write(out_text)
    extra = (f"，胶囊碰撞 {n_added} 个（删除旧碰撞 {n_removed} 个）"
             if cfg["collisions"].get("enabled") else "")
    print(f"OK   {urdf_path} -> {out_path}"
          f"（{len(motors)} motors，{len(unmatched)} 关节未命中规则，"
          f"{len(missing)} 网格缺失，patches {n_patch} 处，collision_rgba {n_rgba} 个{extra}）")
    if missing:
        print(f"  警告: URDF 引用但仓库缺失的网格（已被静默丢弃）: {', '.join(missing)}")
    if args.verbose:
        for j in root.xpath(".//worldbody//joint[@name]"):
            print(f"  [verbose] {j.get('name')}: armature={j.get('armature', '-')} "
                  f"frcrange={j.get('actuatorfrcrange', '-')}")
    return True


def main():
    ap = argparse.ArgumentParser(description="URDF → MuJoCo XML 生成（含浮动基/物理参数/motor/地面）")
    ap.add_argument("urdf_paths", nargs="*", help="URDF 文件（缺省：urdf_reformat.KNOWN）")
    ap.add_argument("-c", "--config", help="YAML 配置（缺省 <模型目录>/urdf_to_xml.yaml）")
    ap.add_argument("-o", "--output", help="输出路径（缺省 <模型目录>/xml/<机器人名>_generated.xml）")
    ap.add_argument("--final", action="store_true",
                    help="生成最终文件 <模型目录>/xml/<机器人名>.xml = 自动结果 + patches 手工补丁")
    ap.add_argument("--check", action="store_true", help="仅内存生成+校验，不写盘")
    ap.add_argument("-v", "--verbose", action="store_true", help="打印每关节最终参数等详情")
    args = ap.parse_args()

    if args.output and len(args.urdf_paths) > 1:
        raise SystemExit("-o 只能配合单个 URDF 使用")
    if not args.urdf_paths:
        base = os.path.dirname(os.path.abspath(__file__))
        args.urdf_paths = [os.path.normpath(os.path.join(base, p)) for p in KNOWN]
    failed = sum(1 for p in args.urdf_paths if not process(p, args))
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
