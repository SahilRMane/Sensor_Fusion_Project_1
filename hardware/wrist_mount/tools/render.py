"""Render STL meshes to PNG views with matplotlib (no GPU needed).

Usage: python render.py out.png part.stl[:color] [part2.stl[:color] ...] [--views iso,front,side,top] [--elev-azim 20,-60]
"""

import argparse

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import trimesh
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

VIEWS = {"iso": (22, -55), "iso2": (22, 125), "front": (0, -90), "back": (0, 90), "side": (0, 0), "top": (90, -90), "bottom": (-90, -90)}
LIGHT = np.array([0.4, -0.6, 0.7]) / np.linalg.norm([0.4, -0.6, 0.7])


def shade(mesh: trimesh.Trimesh, rgb) -> np.ndarray:
    k = 0.45 + 0.55 * np.clip(mesh.face_normals @ LIGHT, 0, 1)
    return np.clip(np.outer(k, rgb), 0, 1)


def render(parts, out, views, title=""):
    fig = plt.figure(figsize=(5 * len(views), 5.2))
    lo = np.min([m.bounds[0] for m, _ in parts], axis=0)
    hi = np.max([m.bounds[1] for m, _ in parts], axis=0)
    centre, half = (lo + hi) / 2, (hi - lo).max() / 2 * 1.05
    for i, view in enumerate(views):
        ax = fig.add_subplot(1, len(views), i + 1, projection="3d")
        for mesh, rgb in parts:
            pc = Poly3DCollection(mesh.triangles, facecolors=shade(mesh, rgb), edgecolors="none", linewidths=0)
            ax.add_collection3d(pc)
        for setter, c in zip((ax.set_xlim, ax.set_ylim, ax.set_zlim), centre):
            setter(c - half, c + half)
        ax.set_box_aspect((1, 1, 1))
        ax.view_init(*VIEWS.get(view, (20, -60)))
        ax.set_title(view, fontsize=10)
        ax.set_xlabel("x"); ax.set_ylabel("y"); ax.set_zlabel("z")
        ax.tick_params(labelsize=6)
    if title:
        fig.suptitle(title)
    fig.tight_layout()
    fig.savefig(out, dpi=110)


COLORS = {"orange": (0.95, 0.55, 0.2), "blue": (0.25, 0.5, 0.95), "grey": (0.6, 0.6, 0.6), "green": (0.3, 0.75, 0.35),
          "black": (0.25, 0.25, 0.28), "red": (0.9, 0.25, 0.2), "sand": (0.85, 0.78, 0.6), "purple": (0.6, 0.35, 0.85)}

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("parts", nargs="+")
    ap.add_argument("--views", default="iso,front,side,top")
    ap.add_argument("--title", default="")
    a = ap.parse_args()
    parts = []
    for spec in a.parts:
        path, _, color = spec.partition(":")
        parts.append((trimesh.load(path, force="mesh"), COLORS.get(color or "grey")))
    render(parts, a.out, a.views.split(","), a.title)
