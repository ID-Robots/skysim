#!/usr/bin/env python3
"""A survey's textured 3D model -> a finished tiles directory for ``skysim --tiles``, in one command
(TASK-4134).

For every 250 m tile the scan touches this writes its photo-textured mesh for the camera
(``.visual``), a solid mesh of what stands above the ground (``.jshape``) and the ground as a height
grid (``.ground``). docs/SCAN_WORLD.md describes the files, the steps and the options.

    cmake --build build --target tile_cooker
    python3 tools/cooker/scan_world.py model.glb world_tiles --origin LAT,LON

This half reads the GLB (Draco with the DracoPy package), places every vertex in the map frame as
``scan_tiles.py`` does, and drops the map's prisms inside the scan's coverage; ``tile_cooker`` does
the rest. A scan without a texture, and any OBJ, goes through ``scan_tiles.py`` unchanged.
"""

from __future__ import annotations

import argparse
import json
import math
import re
import struct
import subprocess
import sys
import tempfile
import zipfile
from array import array
from pathlib import Path

import scan_tiles  # tools/cooker/scan_tiles.py: the model readers, the georeference, the prisms

REPO = Path(__file__).resolve().parents[2]
DEFAULT_TEXEL_CM = 5.0
DEFAULT_TILE_M = 250.0
ID = re.compile(r"[A-Za-z0-9._-]{1,63}")


def scan_id(model: Path) -> str:
    """The scan's id from its file (or project directory) name."""
    name = model.resolve().name if model.is_dir() else model.stem
    return re.sub(r"[^A-Za-z0-9._-]+", "_", name)[:63] or "scan"


def numbers(text: str, option: str, least: int, most: int) -> list[float]:
    """``LAT,LON[,...]`` as finite numbers, the first two in range."""
    try:
        values = [float(v) for v in text.split(",")]
    except ValueError:
        values = []
    if not least <= len(values) <= most or not all(map(math.isfinite, values)):
        raise SystemExit(f"scan_world: {option} {text!r}: expected LAT,LON" + (",ALT" if most > 2 else ""))
    if abs(values[0]) > 90.0 or abs(values[1]) > 180.0:
        raise SystemExit(f"scan_world: {option} {text!r} is not a latitude,longitude")
    return values


def write_work(
    path: Path,
    name: str,
    scan: scan_tiles.Scan,
    enu: list[tuple[float, float]],
    tile_m: float,
    texel_cm: float,
    ground_z: float | None,
) -> None:
    """The hand-over to tile_cooker --scan; its layout is in tools/cooker/scan_cook.h."""
    texture = scan.texture
    assert texture is not None
    places = array("d")
    for (east, north), (_, _, z) in zip(enu, scan.verts, strict=True):
        places.extend((east, north, z))
    corners = array("I")
    for (a, b, c), page in zip(scan.faces, texture.page_of, strict=True):
        corners.extend((a, b, c, page))
    if sys.byteorder == "big":
        for values in (places, corners, texture.uv):
            values.byteswap()
    with path.open("wb") as f:
        ground = math.nan if ground_z is None else ground_z
        f.write(struct.pack("<4sI64s3d", b"SKSW", 1, name.encode(), tile_m, texel_cm, ground))
        f.write(struct.pack("<3I", len(scan.verts), len(scan.faces), len(texture.pages)))
        for values in (places, texture.uv, corners):
            values.tofile(f)
        for page in texture.pages:
            f.write(struct.pack("<Q", len(page)))
            f.write(page)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("model", type=Path, help="ODM project directory, all.zip, .glb or .obj")
    ap.add_argument("out_dir", type=Path, help="the finished tiles directory")
    ap.add_argument("--origin", metavar="LAT,LON[,ZONE]", help="where the model's (0, 0) is (default: its coords.txt)")
    ap.add_argument(
        "--anchor", metavar="LAT,LON[,ALT]", help="the world's origin (default: --buildings' anchor, else the scan's)"
    )
    ap.add_argument(
        "--texel-cm",
        type=float,
        default=DEFAULT_TEXEL_CM,
        help="texture resolution, cm per texel (default 5; never sharper than the source)",
    )
    ap.add_argument("--buildings", type=Path, help="osm_buildings.py output to merge with")
    ap.add_argument("--id", help="the scan's id (default: the model's file name)")
    ap.add_argument("--ground-z", type=float, help="model height that becomes z = 0 (default: found)")
    ap.add_argument("--tile-cooker", type=Path, default=REPO / "build" / "tile_cooker")
    args = ap.parse_args(argv)
    if not (math.isfinite(args.texel_cm) and args.texel_cm > 0.0):
        ap.error("--texel-cm must be positive and finite")
    if args.ground_z is not None and not math.isfinite(args.ground_z):
        ap.error("--ground-z must be a finite number")
    name = scan_id(args.model) if args.id is None else args.id
    if not ID.fullmatch(name):
        ap.error(f"--id {name!r}: 1 to 63 of A-Z a-z 0-9 . _ -")
    if not args.tile_cooker.is_file():
        ap.error(f"{args.tile_cooker} is not there: cmake --build build --target tile_cooker, or give --tile-cooker")
    given = numbers(args.anchor, "--anchor", 2, 3) if args.anchor is not None else None

    base: dict = {}
    if args.buildings is not None:
        if not args.buildings.is_dir():
            ap.error(f"--buildings {args.buildings}: no such directory")
        if (args.buildings / "anchor.json").is_file():
            base = json.loads((args.buildings / "anchor.json").read_text())
    tile_m = float(base.get("tile_size_m") or DEFAULT_TILE_M)

    spec = str(args.model) + (f"@{args.origin}" if args.origin is not None else "")
    try:
        scan = scan_tiles.load_scan(spec, with_texture=True)
    except (OSError, scan_tiles.ScanError, zipfile.BadZipFile, KeyError, IndexError, ValueError) as e:
        raise SystemExit(f"scan_world: {spec}: {e}") from None

    theirs = base.get("origin_wgs84")
    if theirs and given and max(abs(theirs[0] - given[0]), abs(theirs[1] - given[1])) > 1e-7:
        ap.error(f"--anchor {given[:2]} differs from {args.buildings}/anchor.json {theirs[:2]}")
    geo = scan.georef
    # The scan's own origin to seven decimals (a centimetre), which is what index.json records.
    own = [round(v, 7) for v in scan_tiles.utm_to_latlon(geo.easting, geo.northing, geo.zone, geo.northern)]
    anchor: list[float] = given or theirs or own
    lat, lon = float(anchor[0]), float(anchor[1])
    alt = float(anchor[2]) if len(anchor) > 2 else float(theirs[2]) if theirs and len(theirs) > 2 else 0.0

    args.out_dir.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix=".cook_", dir=args.out_dir) as tmp_name:
        tmp = Path(tmp_name)
        command = [str(args.tile_cooker), str(args.out_dir), "--anchor", f"{lat:.7f},{lon:.7f},{alt}"]
        if scan.texture is None:
            print(f"{args.model}: no texture, so collision tiles only, as scan_tiles.py cooks them")
            options = [f"--lat={lat}", f"--lon={lon}", f"--alt={alt}", "--scan", spec]
            options += ["--buildings", str(args.buildings)] if args.buildings is not None else []
            options += [f"--ground-z={args.ground_z}"] if args.ground_z is not None else []
            scan_tiles.main([str(tmp), *options])
        else:
            enu = [geo.to_enu(x, y, lat, lon) for x, y, _ in scan.verts]
            if args.buildings is not None:
                coverage = scan_tiles.coverage_of(enu, scan_tiles.DEFAULT_COVERAGE_CELL_M, scan_tiles.DEFAULT_MARGIN_M)
                kept, total, replaced = scan_tiles.merge_prisms(args.buildings, [coverage])
                print(f"{replaced[0]} of {total} footprints replaced by the scan")
                for tile, pieces in kept.items():
                    scan_tiles.write_tile(tmp / tile, f"the map's prisms outside scan {name}", pieces, [])
            write_work(tmp / "scan.work", name, scan, enu, tile_m, args.texel_cm, args.ground_z)
            command += ["--scan", str(tmp / "scan.work")]
            del enu
        del scan  # the model can be a gigabyte in here: gone before the cooker starts
        command += sorted(str(p) for p in tmp.glob("tile_*.obj"))
        sys.stdout.flush()
        code = subprocess.run(command, check=False).returncode
    if code != 0:
        raise SystemExit(f"scan_world: tile_cooker failed ({code})")
    print(f"wrote {args.out_dir}: skysim --tiles {args.out_dir}, SITL --home {lat:.7f},{lon:.7f},{alt:g},0")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
