"""Generate a sealed measured room with a horizontal engine-driven ferry.

Ferry is a func_tracktrain brush moving from left to right at 96 hu/s.
No production navigation changes are needed to generate or load this fixture.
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

    def entity(kind, origin=None, brush=None, **values):
        values = {"id": next(ids), "classname": kind, **values}
        if origin is not None:
            values["origin"] = " ".join(map(str, origin))
        lines = ["entity", "{", *(f'"{k}" "{v}"' for k, v in values.items())]
        if brush is not None:
            lines.append(brush)
        return "\n".join(lines + ["}"])

    world_brushes = [
        box((-1056, -416, -672), (1056, 416, -640)),  # pit floor, drop > max drop
        box((-1056, -416, 384), (1056, 416, 416)),    # ceiling
        box((-1056, -416, -640), (-1024, 416, 384)),
        box((1024, -416, -640), (1056, 416, 384)),
        box((-1024, -416, -640), (1024, -384, 384)),
        box((-1024, 384, -640), (1024, 416, 384)),
        box((-1024, -256, -64), (-480, 256, 0)),     # left dock
        box((480, -256, -64), (1024, 256, 0)),       # right dock
    ]
    world = "\n".join(["world", "{", f'"id" "{next(ids)}"', '"classname" "worldspawn"',
                       '"mapversion" "1"', '"skyname" "sky_tf2_04"', *world_brushes, "}"])

    left = (-383, 0, -12)
    right = (383, 0, -12)
    ferry_brush = box((-479, -96, -24), (-287, 96, 0))
    entities = [
        entity("func_tracktrain", left, brush=ferry_brush,
               targetname="nav_ferry", target="nav_ferry_left", speed=0, startspeed=96,
               height=0, wheels=64, spawnflags=18, angles="0 0 0", damagetype=0),
        entity("path_track", left, targetname="nav_ferry_left", target="nav_ferry_right"),
        entity("path_track", right, targetname="nav_ferry_right"),
        entity("info_player_teamspawn", (-800, 0, 8), TeamNum=2, angles="0 0 0", StartDisabled=0),
        entity("info_player_teamspawn", (800, 0, 8), TeamNum=3, angles="0 180 0", StartDisabled=0),
        entity("tf_gamerules"),
    ]
    for x in (-800, 0, 800):
        for y in (-220, 220):
            entities.append(entity("light", (x, y, 300), _light="255 245 230 650"))
    vmf = directory / "unibox_nav_moving.vmf"
    vmf.write_text('versioninfo\n{\n"editorversion" "400"\n"mapversion" "1"\n"formatversion" "100"\n}\n'
                   + world + "\n" + "\n".join(entities) + "\n")
    manifest = {
        "roomInterior": {"x": [-1024, 1024], "y": [-384, 384], "z": [-640, 384]},
        "docks": {"leftEnd": -480, "rightStart": 480, "topZ": 0},
        "ferry": {"size": [192, 192, 24], "topZ": 0, "leftCenter": left, "rightCenter": right,
                  "target": "nav_ferry", "input": "ent_fire nav_ferry StartForward", "speed": 96},
        "points": {"A": [-720, 0, 4], "B": [720, 0, 4], "L": [-383, 0, 0],
                   "M": [0, 0, 0], "R": [383, 0, 0]},
    }
    (directory / "unibox_nav_moving.json").write_text(json.dumps(manifest, indent=2) + "\n")
    print(vmf)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", default="output/nav_moving_fixture")
    generate(parser.parse_args().out)
