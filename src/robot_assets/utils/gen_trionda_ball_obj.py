#!/usr/bin/env python3
"""Convert the glTF of the FIFA Trionda ball into a UV-mapped OBJ loadable by MuJoCo 3.1.1.

Why the conversion is needed
--------------
MuJoCo 3.1.1's <mesh> only supports OBJ/STL, not glTF; and its <material> has only
one 2D texture (baseColor), with no normal/metallic texture channels. So here the mesh, UV and node transforms of scene.gltf
are baked into an OBJ, keeping only the baseColor texture.

Coordinates/scale
---------
glTF mesh vertices are in local coordinates; in the scene they are scaled and rotated through the three node levels Sketchfab_model / GLTF_SceneRootNode /
Trionda Ball 2026_0. Here they are baked into world coordinates along the node chain, then the vertices'
mean radius is normalized to --radius (default 0.11 m = the radius of the collision ball on the field). The mesh is a discrete
sphere (vertex radius 0.108~0.111); using the mean radius makes the visual ball coincide with the collision ball overall.

UV orientation
-------
glTF's UV origin is at the top-left of the image (v pointing down), while OBJ/MuJoCo's v=0 corresponds to the bottom of the image,
so the OBJ is written with v' = 1 - v; otherwise the texture would be upside down (FIFA/TRIONDA lettering mirrored).
The U direction is the same in both and needs no flip.

Usage
----
    python3 robot_assets/utils/gen_trionda_ball_obj.py [--radius 0.11]

Default read/write:
    src/robot_assets/Z01_std_robocup/xml/fifa_trionda_ball_world_cup_2026/
        scene.gltf + scene.bin  ->  ball.obj
"""

import argparse
import json
import os
import sys

import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
ASSETS_DIR = os.path.dirname(SCRIPT_DIR)
BALL_DIR = os.path.join(
    ASSETS_DIR, "Z01_std_robocup", "xml", "fifa_trionda_ball_world_cup_2026")
DEFAULT_GLTF = os.path.join(BALL_DIR, "scene.gltf")
DEFAULT_OUT = os.path.join(BALL_DIR, "ball.obj")

COMPONENT_DTYPE = {
    5120: np.int8, 5121: np.uint8, 5122: np.int16,
    5123: np.uint16, 5125: np.uint32, 5126: np.float32,
}
TYPE_WIDTH = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4}


def read_accessor(gltf, binbuf, index):
  """Read an accessor, supporting interleaved bufferView storage (byteStride)."""
  acc = gltf["accessors"][index]
  view = gltf["bufferViews"][acc["bufferView"]]
  width = TYPE_WIDTH[acc["type"]]
  dtype = COMPONENT_DTYPE[acc["componentType"]]
  offset = view.get("byteOffset", 0) + acc.get("byteOffset", 0)
  stride = view.get("byteStride", 0)
  item_size = np.dtype(dtype).itemsize * width
  if stride and stride != item_size:
    rows = [np.frombuffer(binbuf, dtype=dtype, count=width,
                          offset=offset + i * stride)
            for i in range(acc["count"])]
    data = np.stack(rows)
  else:
    data = np.frombuffer(binbuf, dtype=dtype,
                         count=acc["count"] * width, offset=offset)
  return data.reshape(acc["count"], width)


def node_matrix(node):
  """Local matrix of a node (glTF matrix is column-major; identity by default)."""
  if "matrix" in node:
    return np.array(node["matrix"], dtype=np.float64).reshape(4, 4, order="F")
  mat = np.eye(4)
  if "translation" in node:
    mat[:3, 3] = node["translation"]
  if "rotation" in node:  # glTF quaternion order is x y z w
    x, y, z, w = node["rotation"]
    mat[:3, :3] = np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])
  if "scale" in node:
    mat[:3, :3] = mat[:3, :3] @ np.diag(node["scale"])
  return mat


def world_matrix(gltf, mesh_node_index):
  """Multiply along the parent-child chain from the scene root down to the node containing the mesh."""
  nodes = gltf["nodes"]
  parents = {}
  for i, node in enumerate(nodes):
    for child in node.get("children", []):
      parents[child] = i

  chain = []
  cursor = mesh_node_index
  while cursor is not None:
    chain.append(cursor)
    cursor = parents.get(cursor)
  chain.reverse()

  mat = np.eye(4)
  for i in chain:
    mat = mat @ node_matrix(nodes[i])
  return mat


def convert(gltf_path, out_path, radius):
  with open(gltf_path, encoding="utf-8") as handle:
    gltf = json.load(handle)
  bin_uri = gltf["buffers"][0]["uri"]
  with open(os.path.join(os.path.dirname(gltf_path), bin_uri), "rb") as handle:
    binbuf = handle.read()

  # Take the first node with a mesh and its primitive.
  mesh_node = next(i for i, n in enumerate(gltf["nodes"]) if "mesh" in n)
  primitive = gltf["meshes"][gltf["nodes"][mesh_node]["mesh"]]["primitives"][0]
  attrs = primitive["attributes"]

  positions = read_accessor(gltf, binbuf, attrs["POSITION"]).astype(np.float64)
  normals = read_accessor(gltf, binbuf, attrs["NORMAL"]).astype(np.float64)
  texcoords = read_accessor(gltf, binbuf, attrs["TEXCOORD_0"]).astype(np.float64)
  indices = read_accessor(gltf, binbuf, primitive["indices"]).reshape(-1)

  matrix = world_matrix(gltf, mesh_node)
  rot, trans = matrix[:3, :3], matrix[:3, 3]
  positions = positions @ rot.T + trans
  normals = normals @ rot.T
  lengths = np.linalg.norm(normals, axis=1, keepdims=True)
  lengths[lengths == 0] = 1.0
  normals /= lengths

  # Normalize to the collision ball radius (by mean radius; the discrete mesh's radius fluctuates by ±3mm).
  scale = radius / np.linalg.norm(positions, axis=1).mean()
  positions *= scale

  with open(out_path, "w", encoding="utf-8") as handle:
    handle.write("# FIFA TRIONDA Ball World Cup 2026 "
                 "(converted from scene.gltf, radius %.3f m)\n" % radius)
    handle.write("# source: https://sketchfab.com/3d-models/"
                 "fifa-trionda-ball-world-cup-2026-4c577717c59f44a882c48c5d8b5e41f8\n")
    handle.write("# license: CC-BY-4.0\n")
    for value in positions:
      handle.write("v %.6f %.6f %.6f\n" % tuple(value))
    for value in texcoords:
      # glTF's v origin is at the top of the image, OBJ/MuJoCo's at the bottom: flip V when writing the OBJ.
      handle.write("vt %.6f %.6f\n" % (value[0], 1.0 - value[1]))
    for value in normals:
      handle.write("vn %.6f %.6f %.6f\n" % tuple(value))
    for i in range(0, len(indices), 3):
      a, b, c = (int(indices[i + k]) + 1 for k in range(3))
      handle.write("f %d/%d/%d %d/%d/%d %d/%d/%d\n"
                   % (a, a, a, b, b, b, c, c, c))

  print("wrote %s: %d verts, %d tris, radius %.3f m"
        % (out_path, len(positions), len(indices) // 3, radius))


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("--gltf", default=DEFAULT_GLTF, help="输入 scene.gltf")
  parser.add_argument("--out", default=DEFAULT_OUT, help="输出 OBJ")
  parser.add_argument("--radius", type=float, default=0.11, help="归一化半径 (m)")
  args = parser.parse_args()
  convert(args.gltf, args.out, args.radius)
  return 0


if __name__ == "__main__":
  sys.exit(main())
