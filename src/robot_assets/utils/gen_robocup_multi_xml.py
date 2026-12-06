#!/usr/bin/env python3
"""Generate the RoboCup multi-robot scene XML (Z01_std_robocup).

What it does
------
Copies the robot body of the single-robot template Z01_std_parallel_ankle N times (6 by default),
adds a uniform `robot_0X_` prefix to each copy's body/joint/site/geom/camera/sensor/actuator/tendon/equality
names (in MuJoCo 3.1.1 duplicate names make the whole model fail to load),
then reuses the soccer field scene of Z01_std_football_player (grass/white lines/both goals/ball/preview point).

Why a generator instead of writing it by hand
------------------------
One robot's body subtree has 34 bodies, 60 geoms and 19 sites; writing 6 of them by hand is unmaintainable;
a generator script + checked-in output is the only reproducible approach.

How assets are reused (zero mesh duplication)
--------------------------
The output XML's <compiler meshdir> points to Z01_std_football_player/meshes/ (that directory contains
both the robot STLs and center_circle_ring.obj); textures/materials/center-circle mesh are pulled in via <include> of
football_player's scene/soccer_field_assets.xml; the field worldbody (grass/white lines/
both goals/ball/preview point) is copied in **inline** -- only this way can the ball be placed at the center spot
(football_player hides it at z=-100 and leaves visibility to "soccer mode") without modifying
football_player's assets. All includes are written in the main file, so nothing depends on "which directory include resolves against".

The ball's appearance is layered on at generation time: the FIFA Trionda UV-mapped mesh sits in group 0 for display,
and the original analytic collision sphere moves to hidden group 3 (physics parameters unchanged); see the BALL_* constants and
utils/gen_trionda_ball_obj.py.

Usage
----
    python3 robot_assets/utils/gen_robocup_multi_xml.py            # generate
    python3 robot_assets/utils/gen_robocup_multi_xml.py --check    # only validate the output
"""

import argparse
import os
import re
import sys
import xml.etree.ElementTree as ET

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
ASSETS_DIR = os.path.dirname(SCRIPT_DIR)  # robot_assets/

DEFAULT_TEMPLATE = os.path.join(ASSETS_DIR, "Z01_std_parallel_ankle/xml/Z01_std_parallel_ankle.xml")
DEFAULT_FIELD = os.path.join(ASSETS_DIR, "Z01_std_football_player/xml/scene/soccer_field.xml")
DEFAULT_OUTPUT = os.path.join(ASSETS_DIR, "Z01_std_robocup/xml/Z01_std_robocup.xml")
# Subdirectory for robot fragments (relative to the main XML's directory): one complete sub-model file per robot.
ROBOTS_SUBDIR = "robots"

# Physics timestep for the 6-robot scene: 400 Hz (2.5 ms). The single-robot model defaults to 1 ms, but 6 humanoids at 1 ms
# saturate a single core and slow down publishing (measured about 71 Hz); 2.5 ms was measured to hold 200 Hz steadily, and the 5 ms
# publish period is exactly 2 physics steps, so the publish grid stays uniform.
SIM_TIMESTEP = "0.0025"

# Contact solver settings for the 6-robot scene (MuJoCo defaults 100 / 50 / 1e-8). Measured: 50/25/1e-7
# saves about 3 percentage points of single-core usage while keeping 200 Hz real time; contact accuracy must be validated with the actual policy.
SOLVER_ITERATIONS = "50"
SOLVER_LS_ITERATIONS = "25"
SOLVER_TOLERANCE = "1e-7"

# Relative paths from the generated XML to the scene/meshes (relative to the xml/ directory).
FIELD_XML_DIR = "../../Z01_std_football_player/xml/scene"
FIELD_MESH_DIR = "../../Z01_std_football_player/meshes/"

# Ball radius (consistent with ball_geom size in soccer_field.xml).
BALL_RADIUS = 0.11

# Initial ball position: in the RoboCup scene the ball is always visible, so it must be at the center spot instead of "hidden" underground.
# football_player's soccer_field.xml puts the ball at z=-100 (visibility controlled by soccer mode);
# here, when inlining the field, it is moved to the center spot so football_player's assets stay untouched.
BALL_SPAWN = (0.0, 0.0, BALL_RADIUS)
# Placement preview point (mocap body, normally invisible): football_player hides it at z=-100, which stretches the model's
# bounding box to 107m (stat.extent). Putting it 1m below the ground is enough (ball radius 0.05, visually hidden by
# the grass), bringing the bounding box back to field scale; the resulting change in depth-camera frustum is explicitly aligned
# back to football_player's calibration by the VIS_MAP_* constants below.
PREVIEW_HIDDEN_Z = -1.0

# Ball appearance: FIFA TRIONDA Ball World Cup 2026 (CC-BY-4.0, see license.txt in the asset directory).
# MuJoCo 3.1.1 does not support glTF and has no normal/metallic texture channels, so the ball is first converted offline
# by utils/gen_trionda_ball_obj.py into a UV-mapped ball.obj (radius normalized to
# BALL_RADIUS); here the material only gets the baseColor texture.
BALL_ASSET_SUBDIR = "fifa_trionda_ball_world_cup_2026"
BALL_ASSET_DIR = os.path.join(ASSETS_DIR, "Z01_std_robocup", "xml", BALL_ASSET_SUBDIR)
BALL_OBJ = os.path.join(BALL_ASSET_DIR, "ball.obj")
BALL_TEXTURE = os.path.join(BALL_ASSET_DIR, "textures", "basic_fx_baseColor.png")
BALL_VISUAL_GEOM = "ball_visual"
BALL_VISUAL_MESH = "trionda_ball_mesh"
BALL_VISUAL_MATERIAL = "trionda_ball_mat"
BALL_VISUAL_TEXTURE = "trionda_ball_tex"

# Reference paths of assets in the XML: textures are relative to the main XML directory (texturedir empty by default), meshes are relative
# to compiler meshdir (which points to football_player's shared mesh directory, so it has to go back up to robocup/xml).
MAIN_XML_DIR = os.path.dirname(DEFAULT_OUTPUT)
FIELD_MESH_ABS = os.path.normpath(os.path.join(MAIN_XML_DIR, FIELD_MESH_DIR))
BALL_TEXTURE_REL = os.path.relpath(BALL_TEXTURE, MAIN_XML_DIR).replace(os.sep, "/")
BALL_MESH_REL = os.path.relpath(BALL_OBJ, FIELD_MESH_ABS).replace(os.sep, "/")

# Reference attributes: their values are MuJoCo object names inside this robot and must be prefixed in sync with name.
# mesh/material/texture/class/file/objtype point to shared assets or types and must not be prefixed.
REF_ATTRS = ("joint", "joint1", "joint2", "site", "site1", "site2", "objname",
             "tendon", "tendon1", "tendon2", "body", "body1", "body2",
             "geom", "geom1", "geom2")

# Default positions of the 6 robots (static defaults in the XML; at runtime the sim node re-randomizes them by the spawn rules).
DEFAULT_SPAWNS = [
    (1.5, 5.2, -1.5707963267948966),   # robot_01: outside the +y sideline, facing into the field (-y)
    (3.5, 5.2, -1.5707963267948966),   # robot_02
    (5.5, 5.2, -1.5707963267948966),   # robot_03
    (-1.5, -5.2, 1.5707963267948966),  # robot_04: outside the -y sideline, facing into the field (+y)
    (-3.5, -5.2, 1.5707963267948966),  # robot_05
    (-5.5, -5.2, 1.5707963267948966),  # robot_06
]
BASE_Z = 0.9

# Team colors: robot_01..03 (+y sideline side) are the blue team, robot_04..06 (-y sideline side) the red team.
# Only the torso mesh (torso_link) gets the team material; all other parts keep the template's original colors.
# Materials are defined once in the main XML's <asset>; fragments only reference them by name.
TEAM_OF_ROBOT = ("blue", "blue", "blue", "red", "red", "red")
TEAM_COLORS = {
    "blue": "0.10 0.30 0.85 1",
    "red": "0.85 0.12 0.10 1",
}
TEAM_TORSO_MESH = "torso_link"

# Depth camera frustum calibration (aligned with sim_z01_std_football_player).
#
# MuJoCo's depth camera near/far planes = vis.map.znear/zfar * stat.extent, and stat.extent is the
# model bounding-box size: football_player "hides" the ball at z=-100, extent=107.112, giving
# near=1.0711m / far=5355.6m; in this model the ball is at the center spot and the preview point is only 1m underground, extent=23.000,
# so the default multipliers would shrink the depth image values by ~4.65x overall (measured median depth 812 vs 3734),
# meaning depth policies trained in that simulation could not be reused directly.
# Therefore the multipliers are scaled by the extent ratio so the actual near/far planes of both match exactly.
FOOTBALL_EXTENT = 107.112
FOOTBALL_ZNEAR = 0.01
FOOTBALL_ZFAR = 50.0
ROBOCUP_EXTENT = 23.000
VIS_MAP_ZNEAR = FOOTBALL_ZNEAR * FOOTBALL_EXTENT / ROBOCUP_EXTENT   # ≈0.046569
VIS_MAP_ZFAR = FOOTBALL_ZFAR * FOOTBALL_EXTENT / ROBOCUP_EXTENT     # ≈232.847


def prefix_names(elem, prefix):
  """Prefix all name attributes and reference attributes in the subtree (in place).

  Comments in the template were already dropped by ET.parse (insert_comments not enabled), so they are not
  copied 6 times along with the robot.
  """
  if "name" in elem.attrib:
    elem.attrib["name"] = prefix + elem.attrib["name"]
  for attr in REF_ATTRS:
    if attr in elem.attrib:
      elem.attrib[attr] = prefix + elem.attrib[attr]
  for child in elem:
    prefix_names(child, prefix)


def team_material_name(team):
  return "team_%s_mat" % team


def apply_team_colors(body, team):
  """Replace only the hard-coded gray rgba of the torso mesh geom with the team material (in place).

  All other geoms (limbs, head, collision bodies, transparent helpers) keep the template's original colors.
  """
  for geom in body.iter("geom"):
    if geom.get("mesh") != TEAM_TORSO_MESH:
      continue
    del geom.attrib["rgba"]
    geom.set("material", team_material_name(team))


def copy_robot_body(template_body, index, spawn):
  """Copy one robot's body subtree: add prefix + apply team colors + write the default position."""
  body = ET.fromstring(ET.tostring(template_body, encoding="unicode"))
  prefix_names(body, "robot_%02d_" % index)
  apply_team_colors(body, TEAM_OF_ROBOT[index - 1])
  x, y, yaw = spawn
  body.set("pos", "%.4f %.4f %.4f" % (x, y, BASE_Z))
  # compiler angle="radian", so euler is in radians.
  body.set("euler", "0 0 %.10f" % yaw)
  return body


def prefix_block(block, prefix):
  """Copy the actuator/sensor/tendon/equality blocks and add prefixes."""
  clone = ET.fromstring(ET.tostring(block, encoding="unicode"))
  prefix_names(clone, prefix)
  return clone


def indent(elem, level=0):
  """Pretty-format the ElementTree result (equivalent to ET.indent, but compatible with older python)."""
  pad = "\n" + "  " * level
  if len(elem):
    if not elem.text or not elem.text.strip():
      elem.text = pad + "  "
    for child in elem:
      indent(child, level + 1)
      if child.tail or not child.tail.strip():
        child.tail = pad + "  "
    if not elem[-1].tail or not elem[-1].tail.strip():
      elem[-1].tail = pad
  if level and (not elem.tail or not elem.tail.strip()):
    elem.tail = pad


def add_ball_visual(ball_body):
  """Add the FIFA Trionda visual mesh to the ball body and hide the original analytic collision sphere.

  Collision must keep using a sphere: mesh collision uses the convex hull, which has many faces and changes the rolling feel. The collision sphere goes into
  geom group 3 (MuJoCo hides groups 3~5 by default, consistent for the viewer and depth cameras); the visual mesh
  stays in the default group 0; density=0 ensures it does not change the ball's 0.4kg mass and inertia.
  """
  collision = None
  for geom in ball_body.findall("geom"):
    if geom.get("name") == "ball_geom":
      collision = geom
      break
  if collision is None:
    raise SystemExit("足球 body 里没有 ball_geom（碰撞球）")
  collision.set("group", "3")
  ET.SubElement(ball_body, "geom", {
      "name": BALL_VISUAL_GEOM,
      "type": "mesh",
      "mesh": BALL_VISUAL_MESH,
      "material": BALL_VISUAL_MATERIAL,
      "contype": "0",
      "conaffinity": "0",
      "density": "0",
  })


def field_worldbody_elements(field_path):
  """Read the field scene's worldbody fragment and move the ball to the center spot (always-visible scene)."""
  field_root = ET.parse(field_path).getroot()
  # The fragment file itself has <worldbody> as its root tag (no <mujoco> wrapper).
  worldbody = field_root if field_root.tag == "worldbody" else field_root.find("worldbody")
  if worldbody is None:
    raise SystemExit("球场片段缺少 <worldbody>: %s" % field_path)
  elements = [ET.fromstring(ET.tostring(child, encoding="unicode")) for child in worldbody]
  seen_ball = seen_preview = False
  for body in elements:
    if body.get("name") == "soccer_ball":
      body.set("pos", "%.4f %.4f %.4f" % BALL_SPAWN)
      add_ball_visual(body)
      seen_ball = True
    elif body.get("name") == "ball_preview":
      pos = body.get("pos", "0 0 0").split()
      body.set("pos", "%.4f %.4f %.4f" % (float(pos[0]), float(pos[1]), PREVIEW_HIDDEN_Z))
      seen_preview = True
  if not seen_ball:
    raise SystemExit("球场片段里没有 soccer_ball（足球必须位于场心）")
  if not seen_preview:
    raise SystemExit("球场片段里没有 ball_preview（放置预览点）")
  return elements


def _extract_template_parts(template_path):
  """Extract the shared parts (asset/default/lights/ground) and the robot body, actuator/sensor etc. from the single-robot template."""
  template_root = ET.parse(template_path).getroot()
  worldbody = template_root.find("worldbody")
  if worldbody is None:
    raise SystemExit("模板缺少 <worldbody>")

  robot_body = None
  shared_worldbody = []
  for child in list(worldbody):
    if child.tag == "body" and robot_body is None:
      robot_body = child
      continue
    shared_worldbody.append(child)
  if robot_body is None:
    raise SystemExit("模板 worldbody 里没有机器人 body")

  asset = template_root.find("asset")
  actuator = template_root.find("actuator")
  sensor = template_root.find("sensor")
  default = template_root.find("default")
  if asset is None or actuator is None or sensor is None or default is None:
    raise SystemExit("模板缺少 <asset>/<actuator>/<sensor>/<default>")
  return {
      "root": template_root,
      "robot_body": robot_body,
      "shared_worldbody": shared_worldbody,
      "asset": asset,
      "actuator": actuator,
      "sensor": sensor,
      "default": default,
      "tendon_blocks": list(template_root.findall("tendon")),
      "equality_blocks": list(template_root.findall("equality")),
      "contact_blocks": list(template_root.findall("contact")),
  }


def build_robot_model(parts, index, spawn):
  """Generate a **complete sub-model** for one robot (root tag <mujoco>), pulled into the main XML via <include>.

  Why a complete sub-model instead of a body fragment: MuJoCo's <include> merges the fragment's child elements into
  the include location, and only a fragment rooted at <mujoco> lets worldbody / actuator /
  sensor / tendon / equality each land in their proper place (verified in 3.1.1: bodies land at the front of worldbody,
  actuators and sensors merge in include order, qpos order = document order).
  """
  prefix = "robot_%02d_" % (index + 1)
  root = ET.Element("mujoco", {"model": "robot_%02d" % (index + 1)})
  root.append(ET.Comment(
      " 由 robot_assets/utils/gen_robocup_multi_xml.py 生成，请勿手改；"
      "机器人描述的唯一真源是 Z01_std_parallel_ankle/xml/Z01_std_parallel_ankle.xml"))

  world = ET.SubElement(root, "worldbody")
  world.append(copy_robot_body(parts["robot_body"], index + 1, spawn))

  # actuator/sensor: in the template these are "container" tags; copy their children one by one and add prefixes.
  actuators = ET.SubElement(root, "actuator")
  for child in list(parts["actuator"]):
    actuators.append(prefix_block(child, prefix))
  sensors = ET.SubElement(root, "sensor")
  for child in list(parts["sensor"]):
    sensors.append(prefix_block(child, prefix))
  # Same for tendon/equality: keep only one container level, to avoid nesting like <equality><equality>.
  tendons = ET.SubElement(root, "tendon")
  for block in parts["tendon_blocks"]:
    for child in list(block):
      tendons.append(prefix_block(child, prefix))
  equalities = ET.SubElement(root, "equality")
  for block in parts["equality_blocks"]:
    for child in list(block):
      equalities.append(prefix_block(child, prefix))

  indent(root)
  return ET.ElementTree(root)


def build_main(parts, field_path, robot_count, njmax, nconmax):
  """Generate the main XML: keep only global settings + the 6 robots' <include> + shared field/lights/ball.

  The robot bodies live in robots/robot_0X.xml (generated); the main file no longer contains 6 duplicated descriptions.
  """
  root = ET.Element("mujoco", {"model": "Z01_std_robocup"})
  root.append(ET.Comment(
      " 由 robot_assets/utils/gen_robocup_multi_xml.py 生成，请勿手改；"
      "6 台机器人本体在 robots/robot_0X.xml（同样是生成物），"
      "唯一真源是 Z01_std_parallel_ankle/xml/Z01_std_parallel_ankle.xml"))

  ET.SubElement(root, "compiler", {"angle": "radian", "meshdir": FIELD_MESH_DIR})
  # The 6-robot scene uses 2.5 ms + 50/25/1e-7 solver settings (see the constant notes above);
  # robot fragments carry no option, to avoid duplicate definitions.
  ET.SubElement(root, "option", {
      "timestep": SIM_TIMESTEP,
      "iterations": SOLVER_ITERATIONS,
      "ls_iterations": SOLVER_LS_ITERATIONS,
      "tolerance": SOLVER_TOLERANCE,
  })
  ET.SubElement(root, "size", {"njmax": str(njmax), "nconmax": str(nconmax)})
  # Depth camera frustum aligned with football_player (see the VIS_MAP_* notes in the file header).
  visual = ET.SubElement(root, "visual")
  ET.SubElement(visual, "map", {"znear": "%.6f" % VIS_MAP_ZNEAR,
                                "zfar": "%.6f" % VIS_MAP_ZFAR})

  default_clone = ET.fromstring(ET.tostring(parts["default"], encoding="unicode"))
  root.append(default_clone)

  # Shared assets (meshes/textures/materials) are written only once; field resources are pulled in via <include>.
  asset_block = ET.Element("asset")
  for child in list(parts["asset"]):
    asset_block.append(ET.fromstring(ET.tostring(child, encoding="unicode")))
  asset_block.append(ET.Element("include", {"file": "%s/soccer_field_assets.xml" % FIELD_XML_DIR}))
  # Ball appearance (FIFA Trionda): texture/material/UV-mapped mesh; see BALL_*_REL for reference paths.
  ET.SubElement(asset_block, "texture", {
      "name": BALL_VISUAL_TEXTURE, "type": "2d", "file": BALL_TEXTURE_REL})
  ET.SubElement(asset_block, "material", {
      "name": BALL_VISUAL_MATERIAL, "texture": BALL_VISUAL_TEXTURE,
      "specular": "0.5", "shininess": "0.7", "reflectance": "0.1"})
  ET.SubElement(asset_block, "mesh", {
      "name": BALL_VISUAL_MESH, "file": BALL_MESH_REL})
  # Team color materials: referenced by the torso geoms in robots/robot_0X.xml.
  for team, rgba in TEAM_COLORS.items():
    ET.SubElement(asset_block, "material",
                  {"name": team_material_name(team), "rgba": rgba})
  root.append(asset_block)

  # 6 robots: one complete sub-model fragment each. The includes must come before the main file's own <worldbody>
  # so the 6 bases' free joints occupy the front of qpos contiguously (field/ball at the end).
  for index in range(robot_count):
    root.append(ET.Element("include",
                           {"file": "%s/robot_%02d.xml" % (ROBOTS_SUBDIR, index + 1)}))

  # Shared ground/lights + field (inlined: the only thing that needs changing is the ball's initial position; inlining avoids touching
  # football_player's field assets).
  world = ET.Element("worldbody")
  for child in parts["shared_worldbody"]:
    world.append(ET.fromstring(ET.tostring(child, encoding="unicode")))
  for element in field_worldbody_elements(field_path):
    world.append(element)
  root.append(world)

  # Self-collision exclusion: the template's <contact><exclude .../></contact> is copied per robot with body prefixes,
  # so adjacent links (shoulder/hip/wrist etc.) do not self-collide.
  contact_blocks = parts.get("contact_blocks") or []
  if contact_blocks:
    contact = ET.Element("contact")
    for index in range(robot_count):
      prefix = "robot_%02d_" % (index + 1)
      for block in contact_blocks:
        for child in list(block):
          contact.append(prefix_block(child, prefix))
    root.append(contact)

  indent(root)
  return ET.ElementTree(root)


def build(template_path, field_path, robot_count, njmax, nconmax, spawns):
  """Return (main model tree, {fragment path: tree})."""
  parts = _extract_template_parts(template_path)
  main_tree = build_main(parts, field_path, robot_count, njmax, nconmax)
  output_dir = os.path.dirname(DEFAULT_OUTPUT)
  fragments = {}
  for index in range(robot_count):
    path = os.path.join(output_dir, ROBOTS_SUBDIR, "robot_%02d.xml" % (index + 1))
    fragments[path] = build_robot_model(parts, index, spawns[index])
  return main_tree, fragments


def write_xml(tree, output_path):
  os.makedirs(os.path.dirname(output_path), exist_ok=True)
  body = ET.tostring(tree.getroot(), encoding="unicode")
  with open(output_path, "w", encoding="utf-8") as handle:
    handle.write('<?xml version="1.0" encoding="utf-8"?>\n')
    handle.write(body.rstrip() + "\n")


def expand_includes(path, base=None, seen=None):
  """Expand <include file="..."/> in place.

  Include paths are resolved against the main file's directory (consistent with MuJoCo/header_generator): if an included
  fragment includes other files, those are still relative to the main file, not to the fragment itself.
  """
  seen = set() if seen is None else seen
  base = os.path.dirname(os.path.abspath(path)) if base is None else base
  with open(path, encoding="utf-8") as handle:
    text = handle.read()
  out, pos = [], 0
  for match in re.finditer(r'<include\s+file="([^"]+)"\s*/>', text):
    out.append(text[pos:match.start()])
    fragment = os.path.normpath(os.path.join(base, match.group(1)))
    if fragment not in seen:
      seen.add(fragment)
      sub = expand_includes(fragment, base, seen)
      # A fragment may be a "complete sub-model" (root <mujoco>): strip the wrapper after expanding, so what the validation sees
      # is equivalent to MuJoCo's section-merge result (worldbody/actuator/... each in its place).
      sub = re.sub(r'^\s*<\?xml[^>]*\?>', '', sub)
      sub = re.sub(r'<mujoco\b[^>]*>', '', sub, count=1)
      sub = re.sub(r'</mujoco>\s*$', '', sub)
      out.append(sub)
    pos = match.end()
  out.append(text[pos:])
  return "".join(out)


def collect_names(root):
  """Collect all named objects, returned by type as {type: [names]} (used for duplicate-name validation)."""
  per_type = {}
  for elem in root.iter():
    if elem.tag is ET.Comment:
      continue
    name = elem.get("name")
    if not name:
      continue
    # mesh/texture/material inside bodies are shared assets and also take part in the duplicate-name check.
    per_type.setdefault(elem.tag, []).append(name)
  return per_type


def check(output_path):
  """Validate the output: no duplicate names after include expansion; print the model size and each free joint's address."""
  text = expand_includes(output_path)
  # After expansion the <include>s have been replaced, so parse the whole XML directly.
  text = re.sub(r'^\s*<\?xml[^>]*\?>', '', text)
  root = ET.fromstring(text)

  per_type = collect_names(root)
  problems = []
  for tag, names in sorted(per_type.items()):
    duplicates = sorted({n for n in names if names.count(n) > 1})
    if duplicates:
      problems.append("%s 重名: %s" % (tag, duplicates[:5]))

  # Joint counts and free joint addresses (qpos/dof are global offsets; do not assume they start at 0).
  dof_width = {"free": 7, "ball": 4, "slide": 1, "hinge": 1}
  qpos, dof = 0, 0
  free_joints = []
  bodies_with_free = []

  # After expanding fragments the document contains multiple <worldbody> (one per robot sub-model), so
  # iterate over all bodies directly and count only the joints hanging directly under each (nested bodies are not counted twice).
  for body in root.iter("body"):
    for child in body:
      if child.tag == "joint":
        joint_type = child.get("type", "hinge")
        width_q = dof_width.get(joint_type, 1)
        width_v = 6 if joint_type == "free" else width_q
        if joint_type == "free":
          free_joints.append((child.get("name", "<unnamed>"), qpos, dof,
                              body.get("name") or "?"))
        qpos += width_q
        dof += width_v
      elif child.tag == "freejoint":
        free_joints.append((child.get("name", "<unnamed>"), qpos, dof,
                            body.get("name") or "?"))
        qpos += 7
        dof += 6

  ncam = len(per_type.get("camera", []))
  nu = len(per_type.get("motor", [])) + len(per_type.get("position", []))
  print("== %s" % os.path.relpath(output_path, ASSETS_DIR))
  print("   nq=%d nv=%d nu=%d ncam=%d" % (qpos, dof, nu, ncam))
  print("   free joints:")
  for name, qpos_adr, dof_adr, body_path in free_joints:
    print("     %-28s qpos=%3d dof=%3d (%s)" % (name, qpos_adr, dof_adr, body_path))
  sensor_tags = ("gyro", "framequat", "accelerometer", "velocimeter")
  print("   body=%d joint=%d geom=%d site=%d camera=%d motor=%d spatial=%d equality=%d sensor=%d"
        % (len(per_type.get("body", [])), len(per_type.get("joint", [])),
           len(per_type.get("geom", [])), len(per_type.get("site", [])),
           len(per_type.get("camera", [])), len(per_type.get("motor", [])),
           len(per_type.get("spatial", [])),
           # The members of <equality> are <tendon> elements (grouped under tendon by tag in per_type).
           len(per_type.get("tendon", [])),
           sum(len(per_type.get(tag, [])) for tag in sensor_tags)))

  if problems:
    print("   [FAIL] " + "; ".join(problems))
    return 1

  # When python mujoco is available, also do a real load check (its version may be newer than the runtime; only a self-consistency check).
  try:
    import mujoco  # noqa: PLC0415
  except ImportError:
    print("   [ok] 名字唯一（未安装 python mujoco，跳过模型加载校验）")
    return 0
  try:
    model = mujoco.MjModel.from_xml_path(os.path.abspath(output_path))
  except Exception as exc:  # pylint: disable=broad-except
    print("   [FAIL] MuJoCo 加载失败: %s" % exc)
    return 1
  print("   [ok] 名字唯一, MuJoCo 加载成功 (mj %s): nq=%d nv=%d nu=%d ncam=%d ngeom=%d"
        % (mujoco.__version__, model.nq, model.nv, model.nu, model.ncam, model.ngeom))
  near = model.vis.map.znear * model.stat.extent
  far = model.vis.map.zfar * model.stat.extent
  target_near = FOOTBALL_ZNEAR * FOOTBALL_EXTENT
  target_far = FOOTBALL_ZFAR * FOOTBALL_EXTENT
  print("   深度相机 frustum: near=%.4f m far=%.1f m（目标 near=%.4f far=%.1f，与 football_player 一致）"
        % (near, far, target_near, target_far))
  if abs(near - target_near) > 0.02 * target_near or abs(far - target_far) > 0.02 * target_far:
    print("   [FAIL] 深度相机 frustum 与目标偏差过大：模型包围盒（stat.extent=%.3f）变了？"
          "请按比例更新 VIS_MAP_ZNEAR/ZFAR" % model.stat.extent)
    return 1
  if model.nq != qpos:
    print("   [FAIL] 自查 nq=%d 与模型 nq=%d 不一致" % (qpos, model.nq))
    return 1
  return 0


def main():
  parser = argparse.ArgumentParser(description=__doc__,
                                   formatter_class=argparse.RawDescriptionHelpFormatter)
  parser.add_argument("--template", default=DEFAULT_TEMPLATE, help="单机机器人模板 XML")
  parser.add_argument("--field", default=DEFAULT_FIELD, help="球场场景片段 XML（football_player）")
  parser.add_argument("--output", default=DEFAULT_OUTPUT, help="输出 XML")
  parser.add_argument("--count", type=int, default=len(DEFAULT_SPAWNS), help="机器人数量")
  parser.add_argument("--njmax", type=int, default=4000,
                      help="约束 Jacobian 行数上限（6 台人形接触/约束规模远大于单机）")
  parser.add_argument("--nconmax", type=int, default=2000, help="接触点上限")
  parser.add_argument("--check", action="store_true", help="只校验既有产物，不重新生成")
  args = parser.parse_args()

  if args.count != len(DEFAULT_SPAWNS):
    raise SystemExit("机器人数量只支持 %d（站位表写死）" % len(DEFAULT_SPAWNS))

  if not args.check:
    main_tree, fragments = build(args.template, args.field, args.count, args.njmax, args.nconmax,
                                 DEFAULT_SPAWNS)
    write_xml(main_tree, args.output)
    print("已生成 %s" % os.path.relpath(args.output, os.getcwd()))
    for path, tree in sorted(fragments.items()):
      write_xml(tree, path)
      print("已生成 %s" % os.path.relpath(path, os.getcwd()))

  return check(args.output)


if __name__ == "__main__":
  sys.exit(main())
