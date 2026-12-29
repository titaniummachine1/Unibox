"""Generate a small, sealed TF2 map with measured static navigation obstacles."""
import argparse
import itertools
import json
from pathlib import Path


def generate(directory):
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    ids = itertools.count(1)

    def point(p):
        return "(" + " ".join(f"{v:g}" for v in p) + ")"

    def solid(planes, material="DEV/DEV_MEASUREGENERIC01"):
        text = ["solid", "{", f'"id" "{next(ids)}"']
        for plane in planes:
            # VMF plane points use the opposite winding to Source triangle meshes.
            plane = list(reversed(plane))
            a, b, c = plane
            u = [b[i] - a[i] for i in range(3)]
            v = [c[i] - a[i] for i in range(3)]
            normal = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]]
            axis = max(range(3), key=lambda i: abs(normal[i]))
            uaxis = "[0 1 0 0] 0.25" if axis == 0 else "[1 0 0 0] 0.25"
            vaxis = "[0 -1 0 0] 0.25" if axis == 2 else "[0 0 -1 0] 0.25"
            text += ["side", "{", f'"id" "{next(ids)}"',
                     f'"plane" "{" ".join(point(p) for p in plane)}"',
                     f'"material" "{material}"', f'"uaxis" "{uaxis}"',
                     f'"vaxis" "{vaxis}"', '"rotation" "0"',
                     '"lightmapscale" "16"', '"smoothing_groups" "0"', "}"]
        return "\n".join(text + ["}"])

    def box(lo, hi, material="DEV/DEV_MEASUREGENERIC01"):
        x, y, z = lo
        X, Y, Z = hi
        return solid([
            [(x, y, z), (x, y, Z), (x, Y, Z)],
            [(X, Y, z), (X, Y, Z), (X, y, Z)],
            [(X, y, z), (X, y, Z), (x, y, Z)],
            [(x, Y, z), (x, Y, Z), (X, Y, Z)],
            [(x, Y, z), (X, Y, z), (X, y, z)],
            [(x, y, Z), (X, y, Z), (X, Y, Z)],
        ], material)

    def entity(kind, origin=None, **values):
        values = {"id": str(next(ids)), "classname": kind, **values}
        if origin is not None:
            values["origin"] = " ".join(map(str, origin))
        return "entity\n{\n" + "\n".join(f'"{k}" "{v}"' for k, v in values.items()) + "\n}"

    brushes = [
        box((-1056, -800, -64), (1056, 800, 0)),
        box((-1056, -800, 512), (1056, 800, 544)),
        box((-1056, -800, 0), (-1024, 800, 512)),
        box((1024, -800, 0), (1056, 800, 512)),
        box((-1024, -800, 0), (1024, -768, 512)),
        box((-1024, 768, 0), (1024, 800, 512)),
        # A floor-to-ceiling dividing wall, with exactly 64hu doorway width.
        box((-16, -768, 0), (16, -32, 512)),
        box((-16, 32, 0), (16, 768, 512)),
        box((-16, -32, 128), (16, 32, 512)),
        # Staircase: six 18hu risers and 48hu treads, 192hu wide.
        *[box((-864 + i * 48, 384, 0), (-816 + i * 48, 576, (i + 1) * 18)) for i in range(6)],
        box((-576, 384, 0), (-384, 576, 108)),
        # Drop-only 100hu platform; no jump-up route exists.
        box((384, -576, 0), (864, -288, 100)),
        # Explicit low ceiling: 70hu clearance, sufficient only for crouching.
        box((384, 384, 70), (864, 576, 102)),
    ]
    # Ramp rises 128hu across 256hu (26.565 degrees), 192hu wide.
    x, X, y, Y, z, Z = -864, -608, -576, -384, 0, 128
    brushes.append(solid([
        [(x, Y, z), (X, Y, z), (X, y, z)],
        [(X, y, z), (X, y, Z), (x, y, z)],
        [(x, Y, z), (X, Y, Z), (X, Y, z)],
        [(X, Y, z), (X, Y, Z), (X, y, Z)],
        [(x, y, z), (X, y, Z), (X, Y, Z)],
    ]))
    brushes.append(box((-608, -576, 0), (-384, -384, 128)))
    world = '\n'.join(['world', '{', f'"id" "{next(ids)}"', '"mapversion" "1"',
                       '"classname" "worldspawn"', '"skyname" "sky_tf2_04"',
                       '"detailmaterial" "detail/detailsprites"', *brushes, '}'])
    entities = [
        entity("info_player_teamspawn", (-928, 0, 8), TeamNum="2", angles="0 0 0", StartDisabled="0"),
        entity("info_player_teamspawn", (928, 0, 8), TeamNum="3", angles="0 180 0", StartDisabled="0"),
        entity("tf_gamerules"),
    ]
    for lx in (-700, 700):
        for ly in (-500, 0, 500):
            entities.append(entity("light", (lx, ly, 400), _light="255 245 230 600"))
    vmf = directory / "unibox_nav_fundamentals.vmf"
    vmf.write_text('versioninfo\n{\n"editorversion" "400"\n"editorbuild" "10000"\n"mapversion" "1"\n"formatversion" "100"\n"prefab" "0"\n}\n' + world + '\n' + '\n'.join(entities))
    cases = {
        "flat": {"point": [-700, 0, 0], "expected": "standing floor near z=0"},
        "door": {"point": [0, 0, 0], "width": 64, "headroom": 128, "expected": "walkable connection through wall"},
        "wall": {"point": [0, 200, 0], "expected": "no nav inside solid wall"},
        "stairs": {"start": [-930, 480, 0], "goal": [-450, 480, 108], "riser": 18, "expected": "walk to top without offmesh jump"},
        "ramp": {"start": [-930, -480, 0], "goal": [-450, -480, 128], "slope_degrees": 26.565, "expected": "continuous walkable slope, no jump or special cost"},
        "drop": {"start": [624, -432, 100], "goal": [624, -200, 0], "expected": "baked top and downward links; unseeded top pruned from filtered routing"},
        "crouch": {"point": [624, 480, 0], "clearance": 70, "expected": "crouch-only floor"},
    }
    (directory / "unibox_nav_fundamentals.json").write_text(json.dumps(cases, indent=2) + "\n")
    print(vmf)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", default="output/nav_fixture")
    generate(parser.parse_args().out)
