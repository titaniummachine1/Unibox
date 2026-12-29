"""Generate isolated real-door corridors with explicit BSP opening relationships."""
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

    def entity(kind, origin=None, brush=None, connections=(), **values):
        values = {"id": next(ids), "classname": kind, **values}
        if origin is not None:
            values["origin"] = " ".join(map(str, origin))
        lines = ["entity", "{", *(f'"{k}" "{v}"' for k, v in values.items())]
        if brush is not None:
            lines.append(brush)
        if connections:
            lines += ["connections", "{", *(f'"{event}" "{value}"' for event, value in connections), "}"]
        return "\n".join(lines + ["}"])

    # Permission bits describe the approach: 1 = negative X, 2 = positive X.
    configurations = [
        ("negative_only", (-1,), 0, False, 1, False),
        ("positive_only", (1,), 0, False, 2, False),
        ("both_sides", (-1, 1), 0, False, 3, False),
        ("locked", (-1,), 2048, False, 0, False),
        ("disabled", (-1,), 0, True, 0, False),
        ("no_opener", (), 0, False, 0, False),
        ("one_way_with_detour", (-1,), 0, False, 1, True),
    ]
    brushes, entities, cases = [], [], []
    entities.append(entity("filter_activator_tfteam", targetname="red_filter", TeamNum=2, Negated=0))
    entities.append(entity("tf_gamerules"))
    for index, (name, sides, flags, disabled, directions, detour) in enumerate(configurations):
        cy = (index - 3) * 448
        brushes += [
            box((-544, cy-224, -64), (544, cy+224, 0)),
            box((-544, cy-224, 320), (544, cy+224, 352)),
            box((-544, cy-224, 0), (-512, cy+224, 320)),
            box((512, cy-224, 0), (544, cy+224, 320)),
            box((-512, cy-224, 0), (512, cy-192, 320)),
            box((-512, cy+192, 0), (512, cy+224, 320)),
            box((-16, cy-192, 0), (16, cy-48, 320)),
            # The detour omits the upper divider, leaving a 144hu side passage.
            *([] if detour else [box((-16, cy+48, 0), (16, cy+192, 320))]),
            box((-16, cy-48, 128), (16, cy+48, 320)),
        ]
        door = "gate_" + name
        entities.append(entity("func_door", (0, cy, 0),
                               brush=box((-8, cy-48, 0), (8, cy+48, 128)),
                               targetname=door, spawnflags=flags, spawnpos=0,
                               movedir="-90 0 0", speed=512, wait=-1, lip=-8, dmg=0))
        trigger_names = []
        for side in sides:
            trigger = f"opener_{name}_{'negative' if side < 0 else 'positive'}"
            trigger_names.append(trigger)
            x0, x1 = (-192, -32) if side < 0 else (32, 192)
            entities.append(entity("trigger_multiple", (0, cy, 0),
                                   brush=box((x0, cy-48, 0), (x1, cy+48, 112), "TOOLS/TOOLSTRIGGER"),
                                   connections=(("OnStartTouch", f"{door},Open,,0,-1"),
                                                ("OnEndTouchAll", f"{door},Close,,1,-1")),
                                   targetname=trigger, spawnflags=1, StartDisabled=int(disabled),
                                   filtername="red_filter", wait=0.1))
        for x, team, yaw in ((-448, 2, 0), (448, 3, 180)):
            entities.append(entity("info_player_teamspawn", (x, cy, 8), TeamNum=team,
                                   angles=f"0 {yaw} 0", StartDisabled=0))
            entities.append(entity("light", (x, cy, 240), _light="255 245 230 600"))
        cases.append({"name": name, "door": door, "triggers": trigger_names,
                      "start": [-320, cy, 0], "goal": [320, cy, 0], "team": 2,
                      "closed_bounds": [[-8, cy-48, 0], [8, cy+48, 128]],
                      "direction_mask": directions, "initially_locked": bool(flags & 2048),
                      "trigger_disabled": disabled, "has_detour": detour,
                      "forward_route": bool(directions & 1) or detour,
                      "reverse_route": bool(directions & 2) or detour})
    world = "\n".join(["world", "{", f'"id" "{next(ids)}"', '"classname" "worldspawn"',
                       '"mapversion" "1"', '"skyname" "sky_tf2_04"', *brushes, "}"])
    vmf = directory / "unibox_nav_doors.vmf"
    vmf.write_text('versioninfo\n{\n"editorversion" "400"\n"mapversion" "1"\n"formatversion" "100"\n}\n'
                   + world + "\n" + "\n".join(entities) + "\n")
    vmf.with_suffix(".json").write_text(json.dumps(cases, indent=2) + "\n")
    print(f"{vmf}: {len(cases)} isolated cases; doorway 96x128hu; no player-use/touch door flags")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", default="output/nav_door_fixture")
    generate(parser.parse_args().out)
