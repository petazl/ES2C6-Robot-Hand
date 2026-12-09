"""Reconstruct this AP214 export from its product graph, occurrence transforms and B-reps.

Requires Python 3 and NumPy. Run from any directory. All dimensions in millimetres.
"""
from collections import defaultdict
from functools import lru_cache
import csv
import json
from pathlib import Path
import re
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
SRC = HERE.parent / "source_input" / "Arm Assembly FINAL.step"
OUT = HERE / "reconstructed"
src = SRC.read_text(encoding="latin1")
E = {int(i): v for i, v in re.findall(r"^#(\d+)=(.*?);", src, re.M | re.S)}


def ids(s):
    # Some names contain literal '#1'!
    return [int(v) for v in re.findall(r"#(\d+)", re.sub(r"'(?:''|[^'])*'", "", s))]


def bytype(kind):
    return [(i, v) for i, v in E.items() if v.startswith(kind + "(")]


def vector(i):
    return np.array([float(x) for x in E[i].split(",(", 1)[1].split("))")[0].split(",")])


def frame(i):
    p, z, x = map(vector, ids(E[i]))
    m = np.eye(4)
    m[:3, :] = np.column_stack((x, np.cross(z, x), z, p))
    assert np.allclose(m[:3, :3].T @ m[:3, :3], np.eye(3))
    return m


@lru_cache(None)
def closure(items):
    seen = set()
    todo = list(items)
    while todo:
        i = todo.pop()
        if i not in seen:
            seen.add(i)
            todo.extend(ids(E[i]))
    return seen


reps = {ids(E[defshape])[0]: rep for i, s in bytype("SHAPE_DEFINITION_REPRESENTATION")
        for defshape, rep in [ids(s)]}
breps = {a: b for i, s in bytype("SHAPE_REPRESENTATION_RELATIONSHIP") for a, b in [ids(s)]}
children = defaultdict(list)
for i, s in bytype("CONTEXT_DEPENDENT_SHAPE_REPRESENTATION"):
    rel, pds = ids(s)
    occ, = ids(E[pds])
    parent, child = ids(E[occ])
    name = re.search("'([^']+)'", E[occ])[1]
    cr, pr, transform = ids(E[rel])
    assert cr == reps[child] and pr == reps[parent]
    local, placed = ids(E[transform])
    children[parent].append((occ, name, child, frame(placed) @ np.linalg.inv(frame(local))))


parts = []
empty = []
def walk(defid, m, path, occ_id):
    rep = reps[defid]
    if rep in breps:
        contents = [n for n in ids(E[breps[rep]]) if E[n].startswith("MANIFOLD_SOLID_BREP(")]
        assert contents
        parts.append((occ_id, path, m, tuple(contents), rep))
    elif not children[defid]:
        empty.append((occ_id, path))
    for i, name, child, relative in children[defid]:
        walk(child, m @ relative, path + [name], i)


walk(85832, np.eye(4), [], None)


def world(p, m):
    return m[:3, :3] @ p + m[:3, 3]


def clean(x):
    return np.round(np.where(np.abs(x) < 1e-9, 0, x), 8).tolist()


def vertices(part):
    _, _, m, solids, _ = part
    return np.array([world(vector(ids(E[i])[0]), m) for i in closure(solids)
                     if E[i].startswith("VERTEX_POINT(")])


def cylinders(part):
    _, _, m, solids, _ = part
    cyls = []
    for i in sorted(closure(solids)):
        if E[i].startswith("CYLINDRICAL_SURFACE("):
            f = m @ frame(ids(E[i])[0])
            cyls.append((i, float(E[i].rsplit(",", 1)[1][:-1]), f[:3, 3], f[:3, 2]))
    return cyls


def inspect():
    for part in parts:
        i, path, m, solids, _ = part
        vs = vertices(part)
        print(i, "/".join(path), list(solids), "vertex mid/extents",
              clean((vs.max(axis=0) + vs.min(axis=0))/2), clean(vs.max(axis=0) - vs.min(axis=0)))
        if "Horn" in path[-1] or "Yaw_Rotor #1" in path[-1] or "Yaw_Stator" in path[-1]:
            for j, r, p, d in cylinders(part):
                if "Yaw_Stator" not in path[-1] or r > 10:
                    print("  ", j, round(r, 4), clean(p), clean(d))
    print("Empty products:", empty)


if __name__ == "__main__":
    inspect()
