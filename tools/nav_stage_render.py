import argparse
import re
import struct
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.collections import LineCollection, PolyCollection
from matplotlib.patches import Patch

TRI = np.dtype([("v", "<f4", (9,)), ("a", "<u4")])
BOX = np.dtype([("mins", "<f4", (3,)), ("maxs", "<f4", (3,)), ("k", "<u4")])
POINT = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("a", "<u4")])


def load_bin(path, rec):
    b = path.read_bytes()
    if len(b) < 8:
        return np.zeros(0, rec)
    n = struct.unpack_from("<I", b, 4)[0]
    return np.frombuffer(b, rec, count=n, offset=8).copy()


def load_spans(directory, stage, bounds, zmin, zmax):
    out = []
    rx = re.compile(rf"^{stage}_(-?\d+)_(-?\d+)\.bin$")
    for p in (directory / "spans").glob(f"{stage}_*.bin"):
        m = rx.match(p.name)
        if not m:
            continue
        tx, ty = map(int, m.groups())
        a = load_bin(p, POINT)
        core = ((a["x"] >= tx * 480) & (a["x"] < (tx + 1) * 480)
                & (a["y"] >= ty * 480) & (a["y"] < (ty + 1) * 480))
        a = a[core]
        if len(a):
            keep = ((a["x"] >= bounds[0]) & (a["x"] <= bounds[2])
                    & (a["y"] >= bounds[1]) & (a["y"] <= bounds[3])
                    & (a["z"] >= zmin) & (a["z"] <= zmax))
            out.append(a[keep])
    return np.concatenate(out) if out else np.zeros(0, POINT)


def tri_xy(rec):
    return rec["v"].reshape(-1, 3, 3)


def tri_sel(tris, bounds, zmin, zmax):
    # Conservative intersection; XY is clipped by the axes, Z is not a mesh cut.
    lo, hi = tris.min(axis=1), tris.max(axis=1)
    return ((hi[:, 0] >= bounds[0]) & (lo[:, 0] <= bounds[2])
            & (hi[:, 1] >= bounds[1]) & (lo[:, 1] <= bounds[3])
            & (hi[:, 2] >= zmin) & (lo[:, 2] <= zmax))


def box_sel(boxes, bounds, zmin, zmax):
    lo, hi = boxes["mins"], boxes["maxs"]
    return ((hi[:, 0] >= bounds[0]) & (lo[:, 0] <= bounds[2])
            & (hi[:, 1] >= bounds[1]) & (lo[:, 1] <= bounds[3])
            & (hi[:, 2] >= zmin) & (lo[:, 2] <= zmax))


def setup(bounds, title, figsize=(9, 15)):
    fig, ax = plt.subplots(figsize=figsize, dpi=130)
    ax.set_aspect("equal")
    ax.set_xlim(bounds[0], bounds[2])
    ax.set_ylim(bounds[1], bounds[3])
    ax.set_title(title, fontsize=10)
    ax.tick_params(labelsize=6)
    fig.subplots_adjust(left=0.07, right=0.98, bottom=0.03, top=0.96)
    return fig, ax


def save(fig, out):
    fig.savefig(out)
    plt.close(fig)


def draw_tris(ax, tris, faces, edges="none", lw=0.0, alpha=1.0):
    if not len(tris):
        return
    ax.add_collection(PolyCollection(tris[:, :, :2], facecolors=faces, edgecolors=edges,
                                     linewidths=lw, alpha=alpha, antialiased=False))


def draw_boxes(ax, boxes, colors):
    if not len(boxes):
        return
    segs = []
    for b in boxes:
        x0, y0 = b["mins"][0], b["mins"][1]
        x1, y1 = b["maxs"][0], b["maxs"][1]
        segs.append([(x0, y0), (x1, y0), (x1, y1), (x0, y1), (x0, y0)])
    ax.add_collection(LineCollection(segs, colors=colors, linewidths=0.45, alpha=0.55))


def area_colors(areas):
    c = np.full((len(areas), 4), [0.3, 0.8, 0.7, 0.75], dtype=float)  # stand
    c[areas == 2] = [1.0, 0.85, 0.1, 0.85]                            # crouch
    c[(areas == 3) | (areas == 62)] = [0.35, 0.58, 1.0, 0.85]        # slope
    c[areas == 4] = [1.0, 0.55, 0.05, 0.9]                            # jump
    c[areas == 5] = [1.0, 0.45, 0.05, 0.9]                            # duck jump
    c[areas == 6] = [1.0, 0.35, 0.05, 0.9]                            # drop
    c[areas == 7] = [0.65, 0.65, 0.65, 0.8]                           # cut ghost
    c[areas == 0] = [0.45, 0.45, 0.45, 0.35]
    return c


def add_legend(ax):
    handles = [
        Patch(facecolor=(0.3, 0.8, 0.7, 0.75), label="stand"),
        Patch(facecolor=(1.0, 0.85, 0.1, 0.85), label="crouch"),
        Patch(facecolor=(0.35, 0.58, 1.0, 0.85), label="slope"),
        Patch(facecolor=(1.0, 0.55, 0.05, 0.9), label="jump/drop"),
        Patch(facecolor=(0.65, 0.65, 0.65, 0.8), label="cut ghost"),
    ]
    ax.legend(handles=handles, loc="upper left", fontsize=6, framealpha=0.8,
              ncol=5, handlelength=1.0, columnspacing=0.8, borderpad=0.3)


def render(stage_dir, out_dir, bounds, zmin, zmax, prefix):
    d = Path(stage_dir)
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    title_bounds = f"x[{bounds[0]:.0f},{bounds[2]:.0f}] y[{bounds[1]:.0f},{bounds[3]:.0f}] z-overlap[{zmin:.0f},{zmax:.0f}]"

    ext_path = d / "extract_tris.bin"
    if ext_path.exists():
        rec = load_bin(ext_path, TRI)
        tris = tri_xy(rec)[tri_sel(tri_xy(rec), bounds, zmin, zmax)]
        areas = rec["a"][tri_sel(rec["v"].reshape(-1, 3, 3), bounds, zmin, zmax)]
        n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
        nz = n[:, 2] / np.maximum(np.linalg.norm(n, axis=1), 1e-6)
        colors = np.full((len(tris), 4), [0.55, 0.55, 0.55, 0.45])
        colors[nz > 0.45] = [0.2, 0.75, 0.7, 0.55]
        colors[areas == 0] = [0.5, 0.5, 0.5, 0.35]
        fig, ax = setup(bounds, f"{prefix} extract geometry (n={len(tris)}) {title_bounds}")
        draw_tris(ax, tris, colors, alpha=1.0)
        save(fig, out / f"{prefix}_01_extract.png")

    if (d / "brushes.bin").exists():
        boxes = load_bin(d / "brushes.bin", BOX)
        boxes = boxes[box_sel(boxes, bounds, zmin, zmax)]
        fig, ax = setup(bounds, f"{prefix} extracted brush solids / panes (n={len(boxes)}) {title_bounds}")
        if ext_path.exists():
            rec = load_bin(ext_path, TRI)
            tr = rec["v"].reshape(-1, 3, 3)
            sel = tri_sel(tr, bounds, zmin, zmax)
            draw_tris(ax, tr[sel], np.tile([0.5, 0.5, 0.5, 0.15], (int(sel.sum()), 1)))
        bc = np.array([[0.1, 0.8, 0.8, 0.55] if k == 0 else ([1.0, 0.15, 0.1, 0.9] if k == 1 else [1.0, 0.8, 0.1, 0.9])
                       for k in boxes["k"]])
        draw_boxes(ax, boxes, bc)
        ax.text(0.01, 0.01, "cyan=world  red=static entity  yellow=fallback pane", transform=ax.transAxes,
                fontsize=7, color="black", bbox=dict(facecolor="white", alpha=0.6, pad=1))
        save(fig, out / f"{prefix}_02_brushes.png")

    if (d / "walkable.bin").exists():
        rec = load_bin(d / "walkable.bin", TRI)
        tr = rec["v"].reshape(-1, 3, 3)
        sel = tri_sel(tr, bounds, zmin, zmax)
        fig, ax = setup(bounds, f"{prefix} walkable input triangles (n={int(sel.sum())}) {title_bounds}")
        draw_tris(ax, tr[sel], area_colors(rec["a"][sel]), alpha=1.0)
        add_legend(ax)
        save(fig, out / f"{prefix}_03_walkable.png")

    for i, (stage, label) in enumerate([("preclip", "04_preclip_spans"), ("postclip", "05_postclip_spans")]):
        pts = load_spans(d, stage, bounds, zmin, zmax)
        label_stage = "pre-erosion" if stage == "preclip" else "post-erosion"
        fig, ax = setup(bounds, f"{prefix} {label_stage} Recast spans (n={len(pts)}) {title_bounds}")
        if len(pts):
            order = np.argsort(pts["z"])
            p = pts[order]
            ax.scatter(p["x"], p["y"], c=p["z"], s=0.12, marker="s", linewidths=0, cmap="turbo",
                       rasterized=True, vmin=zmin, vmax=zmax)
        save(fig, out / f"{prefix}_{label}.png")

    if (d / "baked.bin").exists():
        rec = load_bin(d / "baked.bin", TRI)
        tr = rec["v"].reshape(-1, 3, 3)
        sel = tri_sel(tr, bounds, zmin, zmax)
        fig, ax = setup(bounds, f"{prefix} baked navmesh pre-cut (n={int(sel.sum())}) {title_bounds}")
        draw_tris(ax, tr[sel], area_colors(rec["a"][sel]), edges="#123", lw=0.08, alpha=0.85)
        add_legend(ax)
        save(fig, out / f"{prefix}_06_baked.png")

    if (d / "cuts.bin").exists():
        cuts = load_bin(d / "cuts.bin", BOX)
        cuts = cuts[box_sel(cuts, bounds, zmin, zmax)]
        fig, ax = setup(bounds, f"{prefix} Clipper2 inputs: baked + cuts (cuts={int((cuts['k']==0).sum())}, tops={int((cuts['k']==1).sum())}) {title_bounds}")
        if (d / "baked.bin").exists():
            rec = load_bin(d / "baked.bin", TRI)
            tr = rec["v"].reshape(-1, 3, 3)
            sel = tri_sel(tr, bounds, zmin, zmax)
            draw_tris(ax, tr[sel], area_colors(rec["a"][sel]), edges="#123", lw=0.08, alpha=0.35)
        colors = ["red" if k == 0 else "orange" for k in cuts["k"]]
        draw_boxes(ax, cuts, colors)
        save(fig, out / f"{prefix}_07_clipper_inputs.png")

    if (d / "cutgraph.bin").exists():
        rec = load_bin(d / "cutgraph.bin", TRI)
        tr = rec["v"].reshape(-1, 3, 3)
        sel = tri_sel(tr, bounds, zmin, zmax)
        fig, ax = setup(bounds, f"{prefix} Clipper2 output cut graph (n={int(sel.sum())}) {title_bounds}")
        draw_tris(ax, tr[sel], area_colors(rec["a"][sel]), edges="#123", lw=0.08, alpha=0.85)
        add_legend(ax)
        save(fig, out / f"{prefix}_08_cutgraph.png")

    if (d / "snapshot.bin").exists():
        rec = load_bin(d / "snapshot.bin", TRI)
        tr = rec["v"].reshape(-1, 3, 3)
        sel = tri_sel(tr, bounds, zmin, zmax)
        fig, ax = setup(bounds, f"{prefix} final render snapshot (n={int(sel.sum())}) {title_bounds}")
        draw_tris(ax, tr[sel], area_colors(rec["a"][sel]), edges="#123", lw=0.08, alpha=0.85)
        add_legend(ax)
        save(fig, out / f"{prefix}_09_snapshot.png")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("stage_dir")
    ap.add_argument("--out", required=True)
    ap.add_argument("--bounds", type=float, nargs=4, default=[-1800, -6800, 1800, 6800],
                    metavar=("X0", "Y0", "X1", "Y1"))
    ap.add_argument("--zrange", type=float, nargs=2, default=[-600, 600])
    ap.add_argument("--prefix", default="")
    a = ap.parse_args()
    render(a.stage_dir, a.out, a.bounds, a.zrange[0], a.zrange[1], a.prefix)
    print("rendered", a.out)


if __name__ == "__main__":
    main()
