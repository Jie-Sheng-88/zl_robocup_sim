#!/usr/bin/env python3
"""Reformat a URDF into the compact "link -> joint -> next link" format (see description/URDF_SPEC.md).

Rules:
1. Top-level elements are traversed in DFS pre-order: output a link first, then each joint whose parent it is (in original file order),
   each joint immediately followed by its child link, recursively. Joint order is exactly the same as in the original file (base -> each chain).
2. Remove all comments (including commented-out old visual/collision blocks and exporter header comments);
   for quadruped models one section navigation comment is kept before each `{left|right}_{front|rear}_hip_roll` joint.
3. Compact child element layout: 2-space indent, self-closing tags without children, written on a single line;
   geometry / material on the same line as their single child element.
4. Number normalization: remove -0 / meaningless trailing zeros; scientific notation such as E-3 / E-6 is converted exactly to
   plain decimals by shifting the decimal point (scientific notation of extreme magnitudes is kept). Values are exactly equal to the original file (at floating-point level).
5. Attribute order normalization: for origin, xyz comes before rpy; others follow the order in URDF_SPEC.md.

Usage:
    python3 urdf_reformat.py [file.urdf ...]
Without arguments, processes the model URDFs registered under description/. A semantic equivalence check is done automatically before writing back
(see urdf_verify.py); nothing is written back if the check fails.
"""
import os
import re
import sys
from lxml import etree
from xml.sax.saxutils import quoteattr

from urdf_verify import compare_roots

# Registered model URDFs (relative to this script's directory)
KNOWN = [
    "../Z01_edm/urdf/Z01_edm.urdf",
    "../Z01_edm_add_head/urdf/Z01_edm_add_head.urdf",
    "../Z01_edm_tmp/urdf/Z01_edm_tmp.urdf",
    "../D015_poc/urdf/D015_poc.urdf",
    "../D015_poc/urdf/D015_poc_align.urdf",
]

# Attributes that need number normalization
NUMERIC_ATTRS = {
    "xyz", "rpy", "rgba", "size", "radius", "length", "scale", "value",
    "lower", "upper", "effort", "velocity", "damping", "friction",
    "ixx", "ixy", "ixz", "iyy", "iyz", "izz",
}

# Canonical attribute order for each tag (unlisted attributes keep their original relative order and follow after)
ATTR_ORDER = {
    "robot":     ["name", "{http://www.ros.org/wiki/xacro}xacro"],
    "link":      ["name"],
    "joint":     ["name", "type", "dont_collapse"],
    "parent":    ["link"],
    "child":     ["link"],
    "origin":    ["xyz", "rpy"],
    "axis":      ["xyz"],
    "limit":     ["lower", "upper", "effort", "velocity"],
    "dynamics":  ["damping", "friction"],
    "mass":      ["value"],
    "inertia":   ["ixx", "ixy", "ixz", "iyy", "iyz", "izz"],
    "mesh":      ["filename", "scale"],
    "box":       ["size"],
    "cylinder":  ["radius", "length"],
    "sphere":    ["radius"],
    "material":  ["name"],
    "color":     ["rgba"],
}

# Canonical child element order for each container
CHILD_ORDER = {
    "joint":    ["origin", "parent", "child", "axis", "dynamics", "limit"],
    "link":     ["inertial", "visual", "collision"],
    "inertial": ["origin", "mass", "inertia"],
    "visual":   ["origin", "geometry", "material"],
    "collision":["origin", "geometry", "material"],
    "material": ["color", "texture"],
}

# Containers with exactly one child element and no text are written on the same line as the child
INLINE = {"geometry", "material"}

NUM_RE = re.compile(r"^([+-]?(?:\d+(?:\.\d*)?|\.\d+))(?:[eE]([+-]?\d+))?$")
NS_RE = re.compile(r"^\{([^}]*)\}(.+)$")


def shift_point(mant: str, exp: int) -> str:
    """Convert mant × 10^exp exactly into a plain decimal string (only by shifting the decimal point)."""
    neg = mant.startswith("-")
    if neg:
        mant = mant[1:]
    i, _, d = mant.partition(".")
    digits = i + d
    p = len(i) + exp
    if p <= 0:
        out = "0." + "0" * (-p) + digits
    elif p >= len(digits):
        out = digits + "0" * (p - len(digits))
    else:
        out = digits[:p] + "." + digits[p:]
    if "." in out:
        ii, dd = out.split(".")
        dd = dd.rstrip("0")
        out = (ii.lstrip("0") or "0") + ("." + dd if dd else "")
    else:
        out = out.lstrip("0") or "0"
    return ("-" if neg else "") + out


def norm_num(tok: str) -> str:
    m = NUM_RE.match(tok)
    if not m:
        return tok
    mant, exp = m.group(1), int(m.group(2) or "0")
    if exp != 0 and -6 <= exp <= 4:
        return shift_point(mant, exp)
    if exp != 0:
        return tok  # scientific notation of extreme magnitude, kept as is
    if float(tok) == 0:
        return "0"
    if "." in tok:  # only remove meaningless trailing zeros
        i, d = tok.split(".")
        d = d.rstrip("0")
        return f"{i}.{d}" if d else i
    return tok


def norm_value(tag: str, attr: str, val: str) -> str:
    if attr in NUMERIC_ATTRS:
        return " ".join(norm_num(t) for t in val.split())
    return val


def sort_children(elem):
    order = CHILD_ORDER.get(elem.tag)
    if not order:
        return
    rank = {t: i for i, t in enumerate(order)}
    # Note: lxml iteration may return different proxy objects, so materialize first to keep id() stable
    children = list(elem)
    pos = {id(c): i for i, c in enumerate(children)}
    children.sort(key=lambda c: rank.get(c.tag, 1000 + pos[id(c)]))
    elem[:] = children


def fmt_attrs(elem):
    attrs = [(k, v) for k, v in elem.attrib.items()]
    order = ATTR_ORDER.get(elem.tag, [])
    rank = {k: i for i, k in enumerate(order)}
    attrs.sort(key=lambda kv: rank.get(kv[0], 1000))
    parts = []
    for k, v in attrs:
        m = NS_RE.match(k)
        if m:  # namespace declaration, restore it to an xmlns: prefix
            parts.append(f"xmlns:{m.group(2)}={quoteattr(m.group(1))}")
        else:
            parts.append(f"{k}={quoteattr(norm_value(elem.tag, k, v))}")
    return (" " + " ".join(parts)) if parts else ""


def serialize(elem, level, out):
    ind = "  " * level
    sort_children(elem)
    a = fmt_attrs(elem)
    if len(elem) == 0:
        out.append(f"{ind}<{elem.tag}{a}/>")
    elif elem.tag in INLINE and len(elem) == 1 and not (elem.text or "").strip():
        parts = [f"{ind}<{elem.tag}{a}>"]
        serialize(elem[0], 0, parts)
        out.append("".join(parts) + f"</{elem.tag}>")
    else:
        out.append(f"{ind}<{elem.tag}{a}>")
        for child in elem:
            serialize(child, level + 1, out)
        out.append(f"{ind}</{elem.tag}>")


def reorder_top(robot):
    """Return the reordered list of top-level elements: materials, mujoco, then DFS link-joint-link."""
    materials = [c for c in robot if c.tag == "material"]
    mujoco = [c for c in robot if c.tag == "mujoco"]
    links = {c.get("name"): c for c in robot if c.tag == "link"}
    joints = [c for c in robot if c.tag == "joint"]

    parent_joints = {}
    for j in joints:
        parent_joints.setdefault(j.find("parent").get("link"), []).append(j)
    child_of = {j.get("name"): j.find("child").get("link") for j in joints}

    roots = [l for l in links.values() if l.get("name") not in set(child_of.values())]
    visited = set()
    emitted_joints = set()
    ordered = []

    def dfs(link):
        name = link.get("name")
        if name in visited:
            return
        visited.add(name)
        ordered.append(link)
        for j in parent_joints.get(name, []):
            ordered.append(j)
            emitted_joints.add(j.get("name"))
            child = child_of[j.get("name")]
            if child in links and child not in visited:
                dfs(links[child])

    for r in roots:
        dfs(r)
    for l in links.values():  # fallback: unreferenced links
        if l.get("name") not in visited:
            ordered.append(l)
    for j in joints:  # fallback: unreferenced joints
        if j.get("name") not in emitted_joints:
            ordered.append(j)
    return materials + mujoco + ordered


def format_text(robot) -> str:
    """Format the <robot> root element as canonical text."""
    out = ['<?xml version="1.0" encoding="utf-8"?>']
    out.append(f"<robot{fmt_attrs(robot)}>")
    blocks = reorder_top(robot)
    leg_re = re.compile(r"^(left|right)_(front|rear)_hip_roll$")
    for blk in blocks:
        out.append("")
        if blk.tag == "joint" and leg_re.match(blk.get("name")):
            leg = blk.get("name").replace("_hip_roll", "")
            out.append(f"  <!-- ========== {leg}_leg ========== -->")
        serialize(blk, 1, out)
    out.append("")
    out.append("</robot>")
    return "\n".join(out) + "\n"


def process(path: str) -> bool:
    parser = etree.XMLParser(remove_comments=True)
    orig = etree.parse(path, parser).getroot()
    text = format_text(orig)
    new = etree.fromstring(text.encode())
    errors, stats = compare_roots(orig, new)
    if errors:
        print(f"FAIL {path}（等价校验未通过，未写回）")
        for e in errors:
            print("  -", e)
        return False
    with open(path, "w") as f:
        f.write(text)
    print(f"OK   {path}  ({stats['links']} links, {stats['joints']} joints, 已写回)")
    return True


def main():
    args = sys.argv[1:]
    if not args:
        base = os.path.dirname(os.path.abspath(__file__))
        args = [os.path.normpath(os.path.join(base, p)) for p in KNOWN]
    failed = [p for p in args if not process(p)]
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
