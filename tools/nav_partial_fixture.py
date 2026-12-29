"""Generate a sealed room with isolated partial-edge nav fixture lanes.

World geometry only: no movers or production navigation changes. Lanes are
separated by pits and placed inside different horizontal tile rows so partial
seam portals are controlled by the explicit vertical seam x=480.
"""
import argparse
import itertools
import json
from pathlib import Path


def generate(directory):
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    ids = itertools.count(1)

    def box(lo, hi, material="DEV/DEV_MEASUREGENERIC01"):
        x, y, z = lo
        X, Y, Z = hi
        planes = [
            [(x, y, z), (x, y, Z), (x, Y, Z)],
            [(X, Y, z), (X, Y, Z), (X, y, Z)],
            [(X, y, z), (X, y, Z), (x, y, Z)],
            [(x, Y, z), (x, Y, Z), (X, Y, Z)],
            [(x, Y, z), (X, Y, z), (X, y, z)],
            [(x, y, Z), (X, y, Z), (X, Y, Z)],
        ]
        lines = ["solid", "{", f'"id" "{next(ids)}"']
        for plane in planes:
            a, b, c = reversed(plane)
            u = [b[i] - a[i] for i in range(3)]
            v = [c[i] - a[i] for i in range(3)]
            normal = [u[1]*v[2]-u[2]*v[1], u[2]*v[0]-u[0]*v[2], u[0]*v[1]-u[1]*v[0]]
            axis = max(range(3), key=lambda i: abs(normal[i]))
            points = " ".join("(" + " ".join(map(str, p)) + ")" for p in (a, b, c))
            uaxis = "[0 1 0 0] 0.25" if axis == 0 else "[1 0 0 0] 0.25"
            vaxis = "[0 -1 0 0] 0.25" if axis == 2 else "[0 0 -1 0] 0.25"
            lines += ["side", "{", f'"id" "{next(ids)}"', f'"plane" "{points}"',
                      f'"material" "{material}"', f'"uaxis" "{uaxis}"', f'"vaxis" "{vaxis}"',
                      '"rotation" "0"', '"lightmapscale" "16"', '"smoothing_groups" "0"', "}"]
        return "\n".join(lines + ["}"])

    def prism_brush(vertices, faces, material="DEV/DEV_MEASUREGENERIC01"):
        cx = sum(v[0] for v in vertices) / len(vertices)
        cy = sum(v[1] for v in vertices) / len(vertices)
        cz = sum(v[2] for v in vertices) / len(vertices)
        center = (cx, cy, cz)
        lines = ["solid", "{", f'"id" "{next(ids)}"']
        for face in faces:
            a, b, c = face[0], face[1], face[2]
            u = [b[i] - a[i] for i in range(3)]
            v = [c[i] - a[i] for i in range(3)]
            n = [u[1]*v[2]-u[2]*v[1], u[2]*v[0]-u[0]*v[2], u[0]*v[1]-u[1]*v[0]]
            if sum(n[i] * (center[i] - a[i]) for i in range(3)) < 0:
                b, c = c, b
            points = " ".join("(" + " ".join(map(str, p)) + ")" for p in (a, b, c))
            uaxis = "[0 1 0 0] 0.25"
            vaxis = "[0 0 -1 0] 0.25"
            lines += ["side", "{", f'"id" "{next(ids)}"', f'"plane" "{points}"',
                      f'"material" "{material}"', f'"uaxis" "{uaxis}"', f'"vaxis" "{vaxis}"',
                      '"rotation" "0"', '"lightmapscale" "16"', '"smoothing_groups" "0"', "}"]
        return "\n".join(lines + ["}"])

    def ramp(x0, x1, y0, y1, zbottom, zlo, zhi):
        b00, b10 = (x0, y0, zbottom), (x1, y0, zbottom)
        b11, b01 = (x1, y1, zbottom), (x0, y1, zbottom)
        t00, t10 = (x0, y0, zlo), (x1, y0, zlo)
        t11, t01 = (x1, y1, zhi), (x0, y1, zhi)
        verts = [b00, b10, b11, b01, t00, t10, t11, t01]
        faces = [
            [t00, t10, t11, t01],
            [b00, b01, b11, b10],
            [b00, b10, t10, t00],
            [b10, b11, t11, t10],
            [b11, b01, t01, t11],
            [b01, b00, t00, t01],
        ]
        return prism_brush(verts, faces)

    def entity(kind, origin=None, brush=None, **values):
        values = {"id": next(ids), "classname": kind, **values}
        if origin is not None:
            values["origin"] = " ".join(map(str, origin))
        lines = ["entity", "{", *(f'"{k}" "{v}"' for k, v in values.items())]
        if brush is not None:
            lines.append(brush)
        return "\n".join(lines + ["}"])

    world_brushes = [
        box((-192, -96, -672), (1056, 2912, -640)),      # pit floor
        box((-192, -96, 448), (1056, 2912, 480)),        # ceiling
        box((-224, -128, -640), (-192, 2912, 448)),      # outer walls
        box((1056, -128, -640), (1088, 2912, 448)),
        box((-192, -128, -640), (1056, -96, 448)),
        box((-192, 2912, -640), (1056, 2944, 448)),
        # Lane 1: partial drop. A1 long edge x=480 y32..320; B1 covers y32..160;
        # lower C1 lies under uncovered y192..320.
        box((240, 32, -32), (480, 320, 0)),
        box((480, 32, -32), (608, 160, 0)),
        box((480, 192, -112), (720, 320, -80)),
        # Lane 2: partial jump landing. D2 uncovered left edge y590..950;
        # W2 covers y490..590; S2 is 30hu away at z0.
        box((360, 490, -32), (480, 590, 40)),
        box((480, 490, -32), (720, 950, 40)),
        box((330, 800, -32), (450, 950, 0)),
        # Lane 3: two exposed gaps on A3 edge y1100..1356.
        box((240, 1100, -32), (480, 1356, 0)),
        box((480, 1164, -32), (608, 1228, 0)),
        box((480, 1292, -32), (608, 1356, 0)),
        box((480, 1084, -112), (720, 1174, -80)),
        box((480, 1218, -112), (720, 1302, -80)),
        # Lane 4: fully covered edge.
        box((240, 1500, -32), (480, 1700, 0)),
        box((480, 1500, -32), (608, 1700, 0)),
        # Lane 5: narrow exposed landing. D5 left edge y1980..2236; W5 covers
        # y1980..2200 leaving only 36hu exposed; S5 samples align near far end.
        box((408, 1980, -32), (480, 2200, 40)),
        box((480, 1980, -32), (720, 2236, 40)),
        box((240, 2215, -32), (340, 2335, 0)),
        # Lane 6: exposed drop from long edge against a full-width descending
        # ramp. No XY boundary along the seam; height clipping leaves an exposed
        # interval on the left edge.
        box((240, 2460, -32), (480, 2756, 0)),
        ramp(480, 720, 2460, 2756, -200, 0, -160),
    ]
    world = "\n".join(["world", "{", f'"id" "{next(ids)}"', '"classname" "worldspawn"',
                       '"mapversion" "1"', '"skyname" "sky_tf2_04"', *world_brushes, "}"])
    spawns = [
        (360, 260, 8), (390, 875, 8), (360, 1230, 8), (360, 1600, 8),
        (290, 2260, 8), (600, 2100, 48), (360, 2620, 8),
    ]
    entities = [
        entity("info_player_teamspawn", origin, TeamNum=2, angles="0 0 0", StartDisabled=0)
        for origin in spawns
    ]
    entities.append(entity("tf_gamerules"))
    for x, y in ((0, 300), (500, 800), (0, 1300), (500, 1800), (100, 2300)):
        entities.append(entity("light", (x, y, 360), _light="255 245 230 900"))
    vmf = directory / "unibox_nav_partial_edges.vmf"
    vmf.write_text('versioninfo\n{\n"editorversion" "400"\n"mapversion" "1"\n"formatversion" "100"\n}\n'
                   + world + "\n" + "\n".join(entities) + "\n", encoding="utf-8")
    manifest = {
        "roomInterior": {"x": [-192, 1056], "y": [-96, 2912], "z": [-640, 448]},
        "seamX": 480,
        "tileWorld": 480,
        "spawns": spawns,
        "lanes": [
            {"name": "partial_drop", "start": [360, 260, 1], "goal": [560, 250, -79],
             "expect": "drop", "covered": [32, 160], "exposed": [160, 320]},
            {"name": "partial_jump", "start": [390, 875, 1], "goal": [560, 875, 41],
             "expect": "jump", "covered": [490, 590], "exposed": [590, 950]},
            {"name": "two_gaps", "starts": [[360, 1130, 1], [360, 1260, 1]],
             "goals": [[560, 1130, -79], [560, 1260, -79]], "expect": "drop",
             "exposed": [[1100, 1164], [1228, 1292]]},
            {"name": "fully_covered", "start": [360, 1600, 1], "goal": [540, 1600, 1],
             "expect": "walk", "covered": [1500, 1700], "exposed": []},
            {"name": "narrow_exposed", "start": [290, 2260, 1], "goal": [600, 2100, 41],
             "expect": "no_jump", "exposed": [2200, 2236]},
            {"name": "partial_deep_drop", "start": [360, 2620, 1], "goal": [600, 2640, -97],
             "expect": "drop", "covered": [2460, 2509], "exposed": [2509, 2756]},
        ],
    }
    (directory / "unibox_nav_partial_edges.json").write_text(json.dumps(manifest, indent=2) + "\n")
    print(vmf)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", default="output/nav_partial_fixture")
    generate(parser.parse_args().out)
