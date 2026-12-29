import argparse
import math
import struct
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection, LineCollection
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from nav_stage_render import area_colors

TF_MAPS = Path(r"C:\Program Files (x86)\Steam\steamapps\common\Team Fortress 2\tf\maps")


def load_navc(path):
    b = Path(path).read_bytes()
    magic = b[:8]
    if magic != b"NAVV2CA1":
        raise ValueError(f"bad magic {magic!r}")
    ver, hsz = struct.unpack_from("<II", b, 8)
    bsp_key, params = struct.unpack_from("<QQ", b, 16)
    min_tx, min_ty, count_x, count_y, tile_count, link_count, node_count = struct.unpack_from("<iiiiIII", b, 32)
    o = hsz
    tris = []
    areas = []
    tiles = []
    for _ in range(tile_count):
        tx, ty, nt = struct.unpack_from("<iiI", b, o)
        o += 12
        base = len(tris)
        for _ in range(nt):
            vals = struct.unpack_from("<9f", b, o)
            o += 36
            area = b[o]
            o += 1
            tris.append(vals)
            areas.append(area)
        tiles.append((tx, ty, base, nt))
    links = []
    link_meta = []
    for _ in range(link_count):
        u_from, u_to, typ = struct.unpack_from("<III", b, o)
        o += 12
        a = struct.unpack_from("<3f", b, o); o += 12
        c = struct.unpack_from("<3f", b, o); o += 12
        link_meta.append((u_from, u_to, typ, a, c))
    for i in range(link_count):
        span = struct.unpack_from("<6f", b, o); o += 24
        links.append((*link_meta[i], span))
    if o != len(b):
        print(f"warning parsed {o}/{len(b)} bytes")
    tris = np.array(tris, dtype=np.float32).reshape(-1, 3, 3)
    return {
        "version": ver, "bsp_key": bsp_key, "params": params,
        "min_tx": min_tx, "min_ty": min_ty, "count_x": count_x, "count_y": count_y,
        "node_count": node_count, "tris": tris, "areas": np.array(areas, dtype=np.uint8),
        "links": links, "tiles": tiles,
    }


def load_bsp_world(bsp_path):
    import bsp_tool
    b = bsp_tool.load_bsp(str(bsp_path))
    verts = np.array([[v.x, v.y, v.z] for v in b.VERTICES], dtype=np.float32)
    faces = []
    normals = []
    for fi, f in enumerate(b.FACES):
        plane = b.PLANES[f.plane]
        n = np.array([plane.normal.x, plane.normal.y, plane.normal.z], dtype=np.float32)
        if f.side:
            n = -n
        idx = []
        for e in range(f.num_edges):
            se = b.SURFEDGES[f.first_edge + e]
            edge_idx = abs(se)
            if edge_idx >= len(b.EDGES):
                continue
            e0, e1 = b.EDGES[edge_idx]
            vi = e1 if se < 0 else e0
            idx.append(vi)
        if len(idx) < 3:
            continue
        # Some faces reference >3 vertices; make a fan.
        v0 = verts[idx[0]]
        for k in range(1, len(idx) - 1):
            faces.append(np.stack([v0, verts[idx[k]], verts[idx[k + 1]]]))
            normals.append(n)
    ents = b.ENTITIES
    markers = []
    for d in ents:
        cn = d.get("classname", "")
        if cn in ("team_control_point", "team_control_point_master", "info_player_teamspawn",
                  "info_player_start", "item_teamflag", "func_flag_alert", "prop_dynamic",
                  "func_door", "prop_door_rotating", "trigger_capture_area", "trigger_multiple"):
            try:
                o = tuple(float(x) for x in d.get("origin", "0 0 0").split())
            except Exception:
                o = None
            markers.append((cn, d.get("targetname", ""), d.get("model", ""), o, d))
    return {
        "faces": np.array(faces, dtype=np.float32).reshape(-1, 3, 3),
        "normals": np.array(normals, dtype=np.float32).reshape(-1, 3),
        "markers": markers,
        "bsp": b,
    }


def render_topdown(nav, world, out_path, bounds=None, zmin=-1e9, zmax=1e9, title=None, cmap="viridis"):
    tris = nav["tris"]
    areas = nav["areas"]
    zc = tris[:, :, 2].mean(axis=1)
    mask = (zc >= zmin) & (zc <= zmax)
    # world floor/wall masks
    nz = world["normals"][:, 2] if len(world["faces"]) else np.array([])
    floor = world["faces"][nz > 0.45] if len(nz) else np.zeros((0, 3, 3), np.float32)
    wall = world["faces"][(nz <= 0.45) & (nz > -0.45)] if len(nz) else np.zeros((0, 3, 3), np.float32)
    fig, ax = plt.subplots(figsize=(11, 11), dpi=130)
    if len(floor):
        pc = PolyCollection(floor[:, :, :2], facecolors="#d8d8d8", edgecolors="#bbbbbb", linewidths=0.05, alpha=0.5)
        ax.add_collection(pc)
    if len(wall):
        wc = PolyCollection(wall[:, :, :2], facecolors="none", edgecolors="#444444", linewidths=0.15, alpha=0.35)
        ax.add_collection(wc)
    if mask.any():
        # nav mesh colored by height; outline by area.
        colors = plt.get_cmap(cmap)((zc[mask] - zc[mask].min()) / max(1e-3, (zc[mask].max() - zc[mask].min())))
        nc = PolyCollection(tris[mask][:, :, :2], facecolors=colors, edgecolors="#103040", linewidths=0.15, alpha=0.75)
        ax.add_collection(nc)
    # links
    segs = []
    cols = []
    for u_from, u_to, typ, a, c, span in nav["links"]:
        segs.append([(a[0], a[1]), (c[0], c[1])])
        cols.append({1: "#00ff88", 2: "#ff9900", 4: "#ff00ff"}.get(typ, "#ffffff"))
    if segs:
        ax.add_collection(LineCollection(segs, colors=cols, linewidths=0.6, alpha=0.8))
    # markers
    all_xy = tris.reshape(-1, 3)[:, :2]
    if bounds:
        x0, y0, x1, y1 = bounds
    else:
        pad = 400
        x0, y0 = all_xy[:, 0].min() - pad, all_xy[:, 1].min() - pad
        x1, y1 = all_xy[:, 0].max() + pad, all_xy[:, 1].max() + pad
    for cn, name, model, o, d in world["markers"]:
        if not o:
            continue
        if bounds and not (x0 - 100 <= o[0] <= x1 + 100 and y0 - 100 <= o[1] <= y1 + 100):
            continue
        if cn == "team_control_point":
            ax.plot(o[0], o[1], "o", markersize=8, markerfacecolor="none", markeredgecolor="red", markeredgewidth=1.5)
            ax.text(o[0], o[1], f"CP{d.get('point_index', '?')}", color="red", fontsize=8)
        elif cn == "item_teamflag":
            ax.plot(o[0], o[1], "^", markersize=6, color="purple")
        elif cn == "info_player_teamspawn":
            ax.plot(o[0], o[1], ".", markersize=2, color="#0088ff")
        elif cn in ("func_door", "func_door_rotating", "prop_door_rotating"):
            ax.plot(o[0], o[1], "s", markersize=5, markerfacecolor="none", markeredgecolor="#ff6600", markeredgewidth=1.2)
            if name:
                ax.text(o[0], o[1], name.replace("door_", ""), color="#b34700", fontsize=5)
    ax.set_aspect("equal")
    ax.set_xlim(x0, x1)
    ax.set_ylim(y0, y1)
    ax.tick_params(labelsize=6)
    ax.set_title(title or f"nav {out_path.name}")
    fig.subplots_adjust(left=0.04, right=0.98, bottom=0.04, top=0.96)
    fig.savefig(out_path)
    plt.close(fig)


def render_3d(nav, world, out_path, bounds=None, zrange=None, title=None):
    tris = nav["tris"]
    areas = nav["areas"]
    zc = tris[:, :, 2].mean(axis=1)
    def in_bounds(t, margin=0):
        c = t.reshape(-1, 3)
        return ((c[:, 0] >= bounds[0] - margin) & (c[:, 0] <= bounds[2] + margin)
                & (c[:, 1] >= bounds[1] - margin) & (c[:, 1] <= bounds[3] + margin)
                & (c[:, 2] >= zrange[0]) & (c[:, 2] <= zrange[1])).any() if bounds or zrange else np.ones(len(t), bool)
    sel = np.ones(len(tris), bool)
    if bounds:
        cx, cy = tris[:, :, 0].mean(1), tris[:, :, 1].mean(1)
        sel &= (cx >= bounds[0]) & (cx <= bounds[2]) & (cy >= bounds[1]) & (cy <= bounds[3])
    if zrange:
        sel &= (zc >= zrange[0]) & (zc <= zrange[1])
    wf = world["faces"]
    wsel = np.ones(len(wf), bool)
    if bounds:
        wc = wf.mean(1)
        wsel &= (wc[:, 0] >= bounds[0]) & (wc[:, 0] <= bounds[2]) & (wc[:, 1] >= bounds[1]) & (wc[:, 1] <= bounds[3])
    if zrange:
        wsel &= (wf[:, :, 2].mean(1) >= zrange[0]) & (wf[:, :, 2].mean(1) <= zrange[1])
    fig = plt.figure(figsize=(12, 9), dpi=120)
    ax = fig.add_subplot(111, projection="3d")
    if wsel.any():
        ax.add_collection3d(Poly3DCollection(wf[wsel], facecolor="#d0d0d0", edgecolor="#707070",
                                             linewidths=0.05, alpha=0.35))
    if sel.any():
        # color by area type
        colors = area_colors(areas[sel])
        ax.add_collection3d(Poly3DCollection(tris[sel], facecolor=colors, edgecolor="#0b3a54",
                                             linewidths=0.15, alpha=0.75))
    pts = tris[sel].reshape(-1, 3)
    if len(pts):
        mn, mx = pts.min(0), pts.max(0)
    else:
        mn = mx = np.zeros(3)
    if bounds:
        ax.set_xlim(bounds[0], bounds[2]); ax.set_ylim(bounds[1], bounds[3])
    if zrange:
        ax.set_zlim(zrange[0], zrange[1])
    elif len(pts):
        ax.set_zlim(mn[2] - 50, mx[2] + 50)
    ax.set_xlabel("X"); ax.set_ylabel("Y"); ax.set_zlabel("Z")
    ax.view_init(elev=35, azim=-60)
    ax.set_title(title or out_path.name)
    fig.subplots_adjust(left=0, right=1, bottom=0, top=0.97)
    fig.savefig(out_path)
    plt.close(fig)


def export_glb(nav, world, out_path):
    import trimesh
    scene = trimesh.Scene()
    if len(world["faces"]):
        scene.add_geometry(trimesh.Trimesh(vertices=world["faces"].reshape(-1, 3), faces=np.arange(len(world["faces"]) * 3).reshape(-1, 3), process=False), node_name="world")
    tris = nav["tris"]
    areas = nav["areas"]
    for area_id, name in [(1, "nav_stand"), (2, "nav_crouch"), (3, "nav_slope")]:
        sel = tris[areas == area_id]
        if len(sel):
            color = np.rint(area_colors(np.array([area_id]))[0] * 255).astype(np.uint8)
            m = trimesh.Trimesh(vertices=sel.reshape(-1, 3), faces=np.arange(len(sel) * 3).reshape(-1, 3), process=False, vertex_colors=np.tile(color, (len(sel) * 3, 1)))
            scene.add_geometry(m, node_name=name)
    scene.export(out_path)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("map")
    ap.add_argument("--navc", default=None)
    ap.add_argument("--bsp", default=None)
    ap.add_argument("--out", default=None)
    ap.add_argument("--bounds", type=float, nargs=4, default=None, metavar=("X0", "Y0", "X1", "Y1"))
    ap.add_argument("--zrange", type=float, nargs=2, default=None)
    ap.add_argument("--view3d", action="store_true")
    ap.add_argument("--glb", default=None)
    args = ap.parse_args()
    navc = Path(args.navc) if args.navc else TF_MAPS / (args.map + ".navc")
    bsp = Path(args.bsp) if args.bsp else TF_MAPS / (args.map + ".bsp")
    nav = load_navc(navc)
    print(f"navc {navc.name}: v{nav['version']} nodes={nav['node_count']} tiles={len(nav['tiles'])} links={len(nav['links'])}")
    world = load_bsp_world(bsp)
    print(f"bsp {bsp.name}: faces={len(world['faces'])} markers={len(world['markers'])}")
    out = Path(args.out) if args.out else Path(args.map + ("_3d.png" if args.view3d else "_topdown.png"))
    zlo, zhi = args.zrange if args.zrange else (-1e9, 1e9)
    if args.view3d:
        render_3d(nav, world, out, args.bounds, (zlo, zhi) if args.zrange else None,
                  title=f"{args.map} nav 3d")
    else:
        render_topdown(nav, world, out, args.bounds, zlo, zhi, title=f"{args.map} nav topdown z=[{zlo:.0f},{zhi:.0f}]")
    print("wrote", out)
    if args.glb:
        export_glb(nav, world, args.glb)
        print("wrote", args.glb)


if __name__ == "__main__":
    main()
