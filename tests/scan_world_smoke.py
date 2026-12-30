#!/usr/bin/env python3
"""ctest 'scan_world': a textured scan becomes a tiles directory with a picture, a solid and a ground
(TASK-4134, docs/SCAN_WORLD.md).

A made-up yard stands in for a survey: sloping ground with a mound, across the corner of four
tiles; an 8 m box building; and the faults a reconstruction has: a spike and a hole in the ground,
a loose piece in the air, one under the ground and one 30 km away, a centimetre of noise on the walls. It
is one GLB of six primitives on four texture pages (JPEG and PNG, 2.5 to 20 cm per texel) and a plain colour. With DracoPy
installed one of the primitives is Draco-compressed. tools/cooker/scan_world.py cooks it, and:

  * the .visual files show the source's colours at known points on every mip level, at the asked
    resolution or the source's where that is coarser, without the loose pieces;
  * the .ground files follow the ground, without the spike or the piece below it, on under the
    building and the hole, not a number outside, and share their edges bit for bit;
  * skysim's POST /mission/check finds flat walls and a flat roof up to their very edges, a few
    triangles in all, and nothing where the loose piece was;
  * survey_still's pictures show each wall, the roof and the ground in their own colours, and at the
    same pixels the photo's surface is as far away as the solid one: what the camera shows can be hit;
    in the hole of the model's ground, too, they show the ground a drone would land on;
  * tools/guardian/guardian_looks.py --scan takes looks of it whose records hold the scan's id, the
    measured distance to the building where it stands in the path, and no made-up name;
  * two wide halls joined wall to wall, their end reaching past the yard to the scan's rim, are solid
    with the yard's height under them, and a drone comes to rest on a roof; while a terrace on the
    opposite rim stays ground;
  * a scan of bare ground, where nothing stands and no solid tile is written, is a world like any other:
    seen in its colour, solid under a drone that comes down on it, and another drone beside it is in the
    pictures of both its cameras;
  * cooking again clears the old scan's files, prisms inside the scan are replaced, and an OBJ or
    an untextured GLB gives byte for byte what scan_tiles.py and tile_cooker give.

Skipped (77) without numpy and python3-opencv.
Usage: scan_world_smoke.py <skysim> <tile_cooker> <survey_still>   (API port 18730, instances 58 and 59.)
"""

from __future__ import annotations

import contextlib
import importlib.util
import json
import math
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import time
import types
import urllib.error
import urllib.request
import zlib
from collections.abc import Iterator
from pathlib import Path

try:
    import cv2
    import numpy as np
except ImportError:
    print("scan_world: numpy or python3-opencv is missing, skipped")
    raise SystemExit(77) from None

REPO = Path(__file__).resolve().parents[1]
COOKER_DIR = REPO / "tools" / "cooker"
ORIGIN_LAT, ORIGIN_LON = 10.0, 20.5  # nowhere in particular; UTM zone 34
DATUM_M = 90.0  # the yard's z = 0 in the model's own heights
WEST, EAST, SOUTH, NORTH = -32, 40, -24, 24  # the ground, metres about the origin
SPLIT = 4  # west of this the ground is finely textured, east of it coarsely
BOX = (6, 22, -6, 6)  # west, east, south, north
BOX_TOP = 9.0
SPIKE = (-20, -12)
HOLE = (28, 32, -16, -12)
PATCH = (-12, -8, -20, -18)  # 16 triangles of ground on a page of their own
LOOSE = (-27.0, -22.0, -20.0, -16.0, 12.0)  # west, east, south, north, height: 40 triangles
SUNK = (-6.0, -1.0, 6.0, 10.0, -5.0)  # the same under the ground, where it would pull the grid down
FAR = (30000.0, 30005.0, -20.0, -16.0, 13.0)  # and 30 km away, where the grid would have to reach it
HALLS = ((-20, 4, 7.0), (4, 26, 9.0))  # west, east, roof; both from HALLS_SOUTH to HALLS_NORTH
HALLS_SOUTH, HALLS_NORTH, YARD_SOUTH = -48, 12, -40  # the halls' end sticks out of the scanned yard
# Low skylights a sample or two inside the end, where a filter that stops at the yard's rim draws its line.
SKYLIGHTS = ((-14, -12, -43, -42, 0.9), (-8, -6, -43, -41, 0.6), (10, 12, -43, -42, 0.9), (18, 20, -43, -41, 0.6))
TERRACE = (30, 6.0)  # everything north of it is this high
API_PORT, INSTANCE = 18730, 58
WALLS = {  # BGR, and the outward side
    "south": ((40, 40, 220), (0, -1)),
    "east": ((220, 60, 40), (1, 0)),
    "north": ((40, 200, 220), (0, 1)),
    "west": ((200, 40, 200), (-1, 0)),
}
ROOF_BGR, PATCH_BGR, LOOSE_BGR, FIELD_BGR = (225, 225, 225), (0, 128, 255), (255, 0, 255), (60, 60, 200)
FAILURES: list[str] = []
CHECKS = [0]


def check(cond: bool, what: str) -> None:
    CHECKS[0] += 1
    if not cond:
        FAILURES.append(what)
        print(f"FAIL: {what}")


def load(name: str) -> types.ModuleType:
    if str(COOKER_DIR) not in sys.path:
        sys.path.insert(0, str(COOKER_DIR))
    spec = importlib.util.spec_from_file_location(name, COOKER_DIR / f"{name}.py")
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


# ---------------------------------------------------------------------------- the made-up yard


def ground_z(x, y):  # type: ignore[no-untyped-def]  # floats or arrays
    """A 3 % slope with a mound 1.2 m high."""
    return 0.03 * x + 1.2 * np.exp(-((x + 18.0) ** 2 + (y - 10.0) ** 2) / 60.0)


def ground_bgr(x: float, y: float) -> tuple[int, int, int]:
    """Squares of 6 m, each its own colour."""
    i, j = math.floor((x - WEST) / 6.0), math.floor((y - SOUTH) / 6.0)
    return 60 + 37 * i % 160, 70 + 53 * j % 150, 60 + (29 * i + 71 * j) % 170


class Primitive:
    """Vertices with texture coordinates in texels, for one page of the GLB."""

    def __init__(self, page: int | None) -> None:
        self.page = page
        self.verts: list[tuple[float, float, float]] = []
        self.uv: list[tuple[float, float]] = []
        self.faces: list[tuple[int, int, int]] = []

    def grid(self, at, texel, nu: int, nv: int, skip=lambda i, j: False) -> None:  # type: ignore[no-untyped-def]
        """nu x nv quads; ``at(i, j)`` is a corner's place, ``texel(i, j)`` its texture coordinate."""
        base = len(self.verts)
        for j in range(nv + 1):
            for i in range(nu + 1):
                self.verts.append(at(i, j))
                self.uv.append(texel(i, j))
        for j in range(nv):
            for i in range(nu):
                if not skip(i, j):
                    a = base + j * (nu + 1) + i
                    b, c, d = a + 1, a + nu + 2, a + nu + 1
                    self.faces += [(a, b, c), (a, c, d)]


def ground_page(x0: int, x1: int, y0: int, y1: int, cm: float) -> np.ndarray:
    """The ground's colours from above, north up."""
    per_m = 100.0 / cm
    page = np.zeros((round((y1 - y0) * per_m), round((x1 - x0) * per_m), 3), np.uint8)
    for row in range(page.shape[0]):
        y = y1 - (row + 0.5) / per_m
        for i in range(math.floor((x0 - WEST) / 6), math.ceil((x1 - WEST) / 6)):
            left, right = max(x0, WEST + 6 * i), min(x1, WEST + 6 * i + 6)
            colour = ground_bgr(left + 0.01, y)
            page[row, round((left - x0) * per_m) : round((right - x0) * per_m)] = colour
    return page


def ground_primitive(page: int, x0: int, x1: int, y0: int, y1: int, cm: float) -> Primitive:
    prim = Primitive(page)

    def skip(i: int, j: int) -> bool:
        x, y = x0 + i + 0.5, y0 + j + 0.5
        return any(w < x < e and s < y < n for w, e, s, n in (BOX, HOLE, PATCH))

    def at(i: int, j: int) -> tuple[float, float, float]:
        x, y = x0 + i, y0 + j
        return x, y, float(ground_z(x, y)) + (5.0 if (x, y) == SPIKE else 0.0)

    prim.grid(at, lambda i, j: (i * 100.0 / cm, (y1 - y0 - j) * 100.0 / cm), x1 - x0, y1 - y0, skip)
    return prim


def noise(a: float, b: float) -> float:
    return 0.01 * math.sin(2.7 * a) * math.cos(3.1 * b)


def building(page: int) -> tuple[Primitive, np.ndarray]:
    """Walls and roof at 2.5 cm per texel, each in its own colour, packed one texel apart on a
    page that is a garish green everywhere else."""
    prim = Primitive(page)
    per_m = 40.0
    west, east, south, north = BOX
    image = np.full((4 * 401 + 481 + 1, 642, 3), (0, 255, 0), np.uint8)
    corners = {"south": (west, south), "east": (east, south), "north": (east, north), "west": (west, north)}
    top, rows = 1, 9
    for name, (colour, out) in WALLS.items():
        x0, y0 = corners[name]
        along = (-out[1], out[0])  # counter-clockwise round the box
        length = east - west if along[0] else north - south
        image[top : top + 400, 1 : 1 + round(length * per_m)] = colour

        def at(i: int, j: int, x0=x0, y0=y0, along=along, out=out, length=length) -> tuple[float, float, float]:
            x, y = x0 + along[0] * i, y0 + along[1] * i
            foot = float(ground_z(x, y))
            z = foot + (BOX_TOP - foot) * j / rows
            push = noise(i, z) if 0 < i < length and 0 < j < rows else 0.0
            return x + out[0] * push, y + out[1] * push, z

        def texel(i: int, j: int, top=top) -> tuple[float, float]:
            return 1 + i * per_m, top + 400 - j * 400.0 / rows

        prim.grid(at, texel, length, rows)
        top += 401
    image[top : top + 480, 1:641] = ROOF_BGR

    def on_roof(i: int, j: int) -> tuple[float, float, float]:
        inside = 0 < i < east - west and 0 < j < north - south
        return west + i, south + j, BOX_TOP + (noise(i, j) if inside else 0.0)

    prim.grid(on_roof, lambda i, j: (1 + i * per_m, top + 480 - j * per_m), east - west, north - south)
    return prim, image


def yard() -> tuple[list[Primitive], list[tuple[str, np.ndarray]]]:
    walls, wall_page = building(3)
    pages = [
        ("jpeg", ground_page(WEST, SPLIT, SOUTH, 0, 4.0)),
        ("jpeg", ground_page(WEST, SPLIT, 0, NORTH, 4.0)),
        ("png", ground_page(SPLIT, EAST, SOUTH, NORTH, 20.0)),
        ("png", wall_page),
    ]
    prims = [
        ground_primitive(0, WEST, SPLIT, SOUTH, 0, 4.0),
        ground_primitive(1, WEST, SPLIT, 0, NORTH, 4.0),  # the Draco one
        ground_primitive(2, SPLIT, EAST, SOUTH, NORTH, 20.0),
        walls,
    ]
    # A few triangles on their own page are part of the ground, not a loose piece, though rounding
    # has put them 5 mm off their neighbours ...
    patch = Primitive(None)
    patch.grid(
        lambda i, j: (PATCH[0] + i + 0.005, PATCH[2] + j, float(ground_z(PATCH[0] + i, PATCH[2] + j))),
        lambda i, j: (0.0, 0.0),
        PATCH[1] - PATCH[0],
        PATCH[3] - PATCH[2],
    )
    # ... and these are two, whatever their page: they take a corner of the building's.
    loose = Primitive(3)
    for w, e, s, n, height in (LOOSE, SUNK, FAR):

        def at(i: int, j: int, w=w, e=e, s=s, n=n, height=height) -> tuple[float, float, float]:
            return w + (e - w) * i / 5, s + (n - s) * j / 4, height

        loose.grid(at, lambda i, j: (645 + i, 10 - j), 5, 4)
    # A sliver on two of the ground's corners: no surface to speak of, and a large part of the page.
    a, c = ((x, 0.0, float(ground_z(x, 0.0))) for x in (-10.0, -9.0))
    corner = len(loose.verts)
    loose.verts += [a, c, (-9.5, 1e-7, (a[2] + c[2]) / 2)]
    loose.uv += [(0.0, 0.0), (3000.0, 0.0), (0.0, 3000.0)]
    loose.faces.append((corner, corner + 1, corner + 2))
    pages[3] = ("png", np.hstack([wall_page, np.full((len(wall_page), 12, 3), LOOSE_BGR, np.uint8)]))
    return [*prims, patch, loose], pages


def works_z(x: float, y: float) -> float:
    """A level yard with two joined halls with skylights on their end, and a terrace with a ramp."""
    if y >= TERRACE[0]:
        return TERRACE[1]
    for west, east, roof in HALLS:
        if west <= x <= east and HALLS_SOUTH <= y <= HALLS_NORTH:
            return roof + sum(up for w, e, s, n, up in SKYLIGHTS if w <= x <= e and s <= y <= n)
    return max(0.0, TERRACE[1] - 0.15 * (TERRACE[0] - y)) if x >= 40 else 0.0


def works() -> tuple[list[Primitive], list[tuple[str, np.ndarray]]]:
    prim = Primitive(0)
    west, south, wide, deep = -60, HALLS_SOUTH, 120, 60 - HALLS_SOUTH

    def off_scan(i: int, j: int) -> bool:
        return south + j < YARD_SOUTH and not HALLS[0][0] <= west + i < HALLS[1][1]

    prim.grid(
        lambda i, j: (west + i, south + j, works_z(west + i, south + j)),
        lambda i, j: (i, deep - j),
        wide,
        deep,
        off_scan,
    )
    return [prim], [("png", np.full((deep, wide, 3), 128, np.uint8))]


def field() -> tuple[list[Primitive], list[tuple[str, np.ndarray]]]:
    """Ground 48 m square and nothing on it: level in the west, where drones start, sloping in the east."""
    prim = Primitive(0)
    prim.grid(lambda i, j: (i - 24, j - 24, 3.0 + 0.05 * max(i - 24, 0)), lambda i, j: (i, 48 - j), 48, 48)
    return [prim], [("png", np.full((48, 48, 3), FIELD_BGR, np.uint8))]


def to_model(st: types.ModuleType, verts: list[tuple[float, float, float]]) -> list[tuple[float, float, float]]:
    """ENU metres about the origin -> UTM metres about it, z above the datum: ODM's frame."""
    ob = sys.modules["osm_buildings"]
    e0, n0, _, _ = st.latlon_to_utm(ORIGIN_LAT, ORIGIN_LON)
    out = []
    for x, y, z in verts:
        lat = ORIGIN_LAT + math.degrees(y / ob.EARTH_RADIUS_M)
        lon = ORIGIN_LON + math.degrees(x / (ob.EARTH_RADIUS_M * math.cos(math.radians(ORIGIN_LAT))))
        easting, northing, _, _ = st.latlon_to_utm(lat, lon)
        out.append((easting - e0, northing - n0, z + DATUM_M))
    return out


def write_glb(
    path: Path,
    st: types.ModuleType,
    prims: list[Primitive],
    pages: list[tuple[str, np.ndarray]],
    draco: types.ModuleType | None,
    textured: bool = True,
) -> None:
    binary = b""
    views: list[dict] = []
    accessors: list[dict] = []

    def view(data: bytes) -> int:
        nonlocal binary
        views.append({"buffer": 0, "byteOffset": len(binary), "byteLength": len(data)})
        binary += data + b"\0" * (-len(data) % 4)
        return len(views) - 1

    def accessor(values: np.ndarray, kind: str, with_data: bool = True) -> int:
        component = 5125 if values.dtype == np.uint32 else 5126
        count = values.size if kind == "SCALAR" else len(values)
        accessors.append({"componentType": component, "count": count, "type": kind})
        if with_data:
            accessors[-1]["bufferView"] = view(values.tobytes())
        return len(accessors) - 1

    primitives = []
    for number, prim in enumerate(prims):
        verts = np.array(to_model(st, prim.verts), np.float32)
        faces = np.array(prim.faces, np.uint32)
        attributes = {}
        entry: dict = {"mode": 4, "attributes": attributes}
        size = pages[prim.page][1].shape if prim.page is not None else (1, 1)
        uv = (np.array(prim.uv) / (size[1], size[0])).astype(np.float32)
        squeeze = draco is not None and number == 1
        attributes["POSITION"] = accessor(verts, "VEC3", not squeeze)
        entry["indices"] = accessor(faces, "SCALAR", not squeeze)
        if textured:
            entry["material"] = prim.page if prim.page is not None else len(pages)
            if prim.page is not None:
                attributes["TEXCOORD_0"] = accessor(uv, "VEC2", not squeeze)
        if squeeze:
            assert draco is not None
            data = draco.encode(verts.astype(float), faces, quantization_bits=16, tex_coord=uv.astype(float))
            ids = {a["attribute_type"]: a["unique_id"] for a in draco.decode(data).attributes}
            named = {"POSITION": ids[0]} | ({"TEXCOORD_0": ids[3]} if textured else {})
            entry["extensions"] = {"KHR_draco_mesh_compression": {"bufferView": view(data), "attributes": named}}
        primitives.append(entry)
    e0, n0, _, _ = st.latlon_to_utm(ORIGIN_LAT, ORIGIN_LON)
    doc: dict = {
        "asset": {"version": "2.0"},
        "extensionsUsed": ["CESIUM_RTC"] + (["KHR_draco_mesh_compression"] if draco is not None else []),
        "extensions": {"CESIUM_RTC": {"center": [e0, n0, 0.0]}},
        "scenes": [{"nodes": [0]}],
        "nodes": [{"mesh": 0}],
        "meshes": [{"primitives": primitives}],
        "accessors": accessors,
        "bufferViews": views,
    }
    if textured:
        images = []
        for kind, image in pages:
            ok, data = cv2.imencode(".jpg" if kind == "jpeg" else ".png", image)
            assert ok
            images.append({"bufferView": view(data.tobytes()), "mimeType": f"image/{kind}"})
        linear = [((c / 255 + 0.055) / 1.055) ** 2.4 if c > 10 else c / 255 / 12.92 for c in PATCH_BGR[::-1]]
        doc["images"] = images
        doc["textures"] = [{"source": k} for k in range(len(pages))]
        doc["materials"] = [{"pbrMetallicRoughness": {"baseColorTexture": {"index": k}}} for k in range(len(pages))] + [
            {"pbrMetallicRoughness": {"baseColorFactor": [*linear, 1.0]}}
        ]
    doc["buffers"] = [{"byteLength": len(binary)}]
    payload = json.dumps(doc).encode()
    payload += b" " * (-len(payload) % 4)
    body = struct.pack("<II", len(payload), 0x4E4F534A) + payload + struct.pack("<II", len(binary), 0x004E4942) + binary
    path.write_bytes(struct.pack("<4sII", b"glTF", 2, 12 + len(body)) + body)


# ---------------------------------------------------------------------------- reading the files back


def opened(path: Path, magic: bytes, scan: str) -> bytes:
    data = path.read_bytes()
    check(data[:8] == magic + struct.pack("<I", 1), f"{path.name}: magic and version ({data[:8]!r})")
    check(data[8:72] == scan.encode().ljust(64, b"\0"), f"{path.name}: the scan's id ({data[8:72]!r})")
    check(zlib.crc32(data[:-4]) == struct.unpack("<I", data[-4:])[0], f"{path.name}: CRC-32")
    return data


class Ground:
    def __init__(self, path: Path, scan: str) -> None:
        data = opened(path, b"SKYG", scan)
        self.north0, self.east0, self.step, rows, cols = struct.unpack_from("<ddfII", data, 72)
        check(len(data) == 72 + 28 + 4 * rows * cols + 4, f"{path.name}: {rows} x {cols} samples, {len(data)} bytes")
        self.z = np.frombuffer(data, "<f4", rows * cols, 100).reshape(rows, cols)

    def places(self) -> tuple[np.ndarray, np.ndarray]:
        """(east, north) of every sample."""
        rows, cols = self.z.shape
        east, north = np.meshgrid(self.east0 + self.step * np.arange(cols), self.north0 + self.step * np.arange(rows))
        return east, north


class Visual:
    def __init__(self, path: Path, scan: str) -> None:
        data = opened(path, b"SKYV", scan)
        self.cm, verts, tris, pages = struct.unpack_from("<fIII", data, 72)
        at = 88
        self.verts = np.frombuffer(data, "<f4", 5 * verts, at).reshape(-1, 5)
        at += 20 * verts
        self.tris = np.frombuffer(data, "<u4", 4 * tris, at).reshape(-1, 4)
        at += 16 * tris
        self.pages: list[list[np.ndarray]] = []
        for _ in range(pages):
            width, height, levels = struct.unpack_from("<III", data, at)
            at += 12
            check(
                levels >= 1 and width % 2 ** (levels - 1) == 0 and height % 2 ** (levels - 1) == 0, "page halves evenly"
            )
            self.pages.append([])
            for k in range(levels):
                (size,) = struct.unpack_from("<I", data, at)
                image = cv2.imdecode(np.frombuffer(data, np.uint8, size, at + 4), cv2.IMREAD_COLOR)
                at += 4 + size
                check(image is not None and image.shape == (height >> k, width >> k, 3), f"{path.name}: level {k}")
                self.pages[-1].append(image.astype(float))
        check(at == len(data) - 4, f"{path.name}: nothing after the last page")
        check(bool(self.verts[:, 3:].min() >= 0.0 and self.verts[:, 3:].max() <= 1.0), f"{path.name}: uv in 0..1")
        # ENU corners of every triangle
        self.corners = np.stack([self.verts[:, 1], self.verts[:, 0], -self.verts[:, 2]], 1)[self.tris[:, :3]].astype(
            float
        )

    def texel_cm(self, which: np.ndarray) -> float:
        """Metres of surface per texel of the page, over the chosen triangles."""
        p = self.corners[which]
        surface = np.linalg.norm(np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0]), axis=1).sum()
        uv = self.verts[self.tris[which][:, :3]][:, :, 3:].astype(float)
        a, b = uv[:, 1] - uv[:, 0], uv[:, 2] - uv[:, 0]
        size = np.array([self.pages[k][0].shape[0] * self.pages[k][0].shape[1] for k in self.tris[which][:, 3]])
        return 100.0 * math.sqrt(surface / (np.abs(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]) * size).sum())

    def colours(self, triangle: int, weights: np.ndarray) -> list[np.ndarray]:
        """A bilinear read at a point of a triangle, on every level."""
        a, b, c, page = self.tris[triangle]
        u, v = weights @ self.verts[[a, b, c]][:, 3:].astype(float)
        out = []
        for image in self.pages[page]:
            h, w = image.shape[:2]
            x, y = u * w - 0.5, v * h - 0.5
            i, j = math.floor(x), math.floor(y)
            total = np.zeros(3)
            for dj, di in ((0, 0), (0, 1), (1, 0), (1, 1)):
                share = (1 - abs(x - i - di)) * (1 - abs(y - j - dj))
                total += share * image[min(max(j + dj, 0), h - 1), min(max(i + di, 0), w - 1)]
            out.append(total)
        return out

    def find(self, point: tuple[float, float, float], reach: float = 0.03) -> tuple[int, np.ndarray] | None:
        """The triangle within ``reach`` of an ENU point, and where on it the point is."""
        p, a = np.array(point), self.corners[:, 0]
        u, v = self.corners[:, 1] - a, self.corners[:, 2] - a
        n = np.cross(u, v)
        area = np.maximum((n * n).sum(1), 1e-12)
        s = (np.cross(p - a, v) * n).sum(1) / area
        t = (np.cross(u, p - a) * n).sum(1) / area
        off = np.abs(((p - a) * n).sum(1)) / np.sqrt(area)
        hit = np.nonzero((np.minimum(np.minimum(s, t), 1 - s - t) >= -1e-3) & (off <= reach))[0]
        if not len(hit):
            return None
        k = int(hit[np.argmin(off[hit])])
        weights = np.clip([1 - s[k] - t[k], s[k], t[k]], 0.0, 1.0)
        return k, weights / weights.sum()


def wall_points(inset: float) -> list[tuple[str, tuple[float, float, float], tuple[int, int, int]]]:
    """Points on each wall and the roof, the outermost ``inset`` from the edges, with their colour."""
    west, east, south, north = BOX
    out = []
    for name, (colour, side) in WALLS.items():
        for t in (inset, 4.3, 7.6, (12.0 if side[0] else 16.0) - inset):
            for z in (1.7, 5.2, BOX_TOP - inset):
                if side[0]:
                    point = (float(east if side[0] > 0 else west), south + t, z)
                else:
                    point = (west + t, float(north if side[1] > 0 else south), z)
                out.append((name, point, colour))
    for x in (west + inset, 13.3, east - inset):
        for y in (south + inset, 0.6, north - inset):
            out.append(("roof", (x, y, BOX_TOP), ROOF_BGR))
    return out


# ---------------------------------------------------------------------------- the checks


def check_visual(tiles: dict[str, Visual], zero: float, source_triangles: int) -> None:
    total = sum(len(v.tris) for v in tiles.values())
    check(total == source_triangles - 120, f"every triangle but the loose pieces' 120 is there ({total})")
    corners = np.concatenate([v.corners for v in tiles.values()])
    loose = (corners[..., 2] > LOOSE[4] - zero - 1.0) | (corners[..., 2] < SUNK[4] - zero + 1.0)
    check(not loose.any(), "no loose piece in the visual mesh")
    normals = np.cross(corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0])
    centre = corners.mean(1)
    roof = centre[:, 2] > BOX_TOP - zero - 0.05
    check(roof.sum() == 384 and bool((normals[roof][:, 2] > 0).all()), "the roof faces up")
    west = np.abs(corners[:, :, 0] - BOX[0]).max(1) < 0.05
    west &= (np.abs(centre[:, 1]) < BOX[3]) & (centre[:, 2] > 1.0 - zero)
    check(west.sum() > 100 and bool((normals[west][:, 0] < 0).all()), "the west wall faces west")

    def look(point: tuple[float, float, float], want: tuple[int, int, int], levels: int, what: str) -> None:
        at = (point[0], point[1], point[2] - zero)
        for visual in tiles.values():
            found = visual.find(at)
            if found is None:
                continue
            seen = visual.colours(*found)
            for k in range(min(levels, len(seen))):
                worst = float(np.abs(seen[k] - want).max())
                check(worst <= 14.0, f"{what} {point} on level {k}: {seen[k].round()} is not {want}")
            return
        check(False, f"{what} {point}: no triangle there")

    # Walls and roof, a centimetre from their edges too: no other piece's colour on any level.
    for name, point, colour in wall_points(0.01):
        look(point, colour, 99, name)
    # The ground on its three pages, in the middle of the 6 m squares, and the patch of one colour.
    for x in (-29, -17, -5, 1, 19, 37):
        for y in (-21, -9, 3, 21):
            if not any(w - 1 <= x <= e + 1 and s - 1 <= y <= n + 1 for w, e, s, n in (BOX, HOLE, PATCH)):
                look((x + 0.2, y - 0.3, float(ground_z(x + 0.2, y - 0.3))), ground_bgr(x, y), 4, "ground")
    look((-10.3, -19.2, float(ground_z(-10.3, -19.2))), PATCH_BGR, 99, "patch")


def check_texels(tiles: dict[str, Visual], zero: float, asked: float) -> None:
    for what, source, choose in (
        ("building", 2.5, lambda c: c[:, 2] > 3.0 - zero),
        ("west ground", 4.0, lambda c: (c[:, 0] < -21.0) & (c[:, 2] < 2.5 - zero)),
        ("east ground", 20.0, lambda c: (c[:, 0] > 24.0) & (c[:, 2] < 2.5 - zero)),
    ):
        want = max(source, asked)
        for name, visual in tiles.items():
            chosen = choose(visual.corners.mean(1))
            if chosen.any():
                cm = visual.texel_cm(chosen)
                check(abs(cm - want) < 0.03 * want, f"{what} in {name}: {cm:.2f} cm per texel, not {want:g}")


def check_ground(tiles: dict[str, Ground], zero: float) -> None:
    for name, tile in tiles.items():
        x, y = tile.places()
        off = tile.z - (ground_z(x, y) - zero)
        known = np.isfinite(tile.z)
        # A metre is left to the scan's rim; everything inside is ground, holes and all.
        inside = (x > WEST + 1) & (x < EAST - 1) & (y > SOUTH + 1) & (y < NORTH - 1)
        outside = (x < WEST - 1) | (x > EAST + 1) | (y < SOUTH - 1) | (y > NORTH + 1)
        check(bool(known[inside].all()), f"{name}: ground everywhere in the scan")
        check(not known[outside].any(), f"{name}: not a number outside the scan")
        box = (x > BOX[0] - 2) & (x < BOX[1] + 2) & (y > BOX[2] - 2) & (y < BOX[3] + 2)
        spike = (np.abs(x - SPIKE[0]) < 3) & (np.abs(y - SPIKE[1]) < 3)
        sunk = (x > SUNK[0]) & (x < SUNK[1]) & (y > SUNK[2]) & (y < SUNK[3])
        for what, where, limit in (
            ("open ground", inside & ~box & ~spike & ~sunk, 0.06),
            ("where the spike was", inside & spike, 0.06),
            ("above the loose piece", inside & sunk, 0.06),
            ("under the building", inside & box, 0.15),
        ):
            if where.any():
                worst = float(np.abs(off[where]).max())
                check(worst < limit, f"{name}: {what} within {limit} m ({worst:.3f})")
    names = {(tile.east0, tile.north0): tile.z for tile in tiles.values()}
    check(sorted(names) == [(-250.0, -250.0), (-250.0, 0.0), (0.0, -250.0), (0.0, 0.0)], f"four tiles: {sorted(names)}")
    for (east, north), z in names.items():
        for other, ours, theirs in (
            (names.get((east + 250.0, north)), z[:, -1], np.s_[:, 0]),
            (names.get((east, north + 250.0)), z[-1, :], np.s_[0, :]),
        ):
            if other is not None:
                check(np.isfinite(ours).any() and ours.tobytes() == other[theirs].tobytes(), "neighbours share an edge")


def mission_hits(waypoints: list[tuple[float, float, float]]) -> list[tuple[float, float, float]]:
    """ENU hits on a path of ENU points."""
    body = json.dumps({"waypoints_ned": [[y, x, -z] for x, y, z in waypoints], "clearance_m": 0.0}).encode()
    request = urllib.request.Request(f"http://127.0.0.1:{API_PORT}/mission/check", data=body, method="POST")
    with urllib.request.urlopen(request, timeout=15) as response:
        result = json.loads(response.read().decode())
    check(result.get("checked") is True, "skysim had geometry for the probe")
    return [(h["position_ned"][1], h["position_ned"][0], -h["position_ned"][2]) for h in result.get("hits") or []]


def spawn(instance: int, north: float, east: float) -> int:
    body = {"launch_process": False, "instance": instance, "start_north_m": north, "start_east_m": east}
    request = urllib.request.Request(
        f"http://127.0.0.1:{API_PORT}/vehicles", data=json.dumps(body).encode(), method="POST"
    )
    with urllib.request.urlopen(request, timeout=15) as response:
        return int(json.loads(response.read().decode())["id"])


def check_company() -> None:
    """Both of a drone's cameras see another one, grey, where it stands 2 m north of it in the field."""
    first = spawn(INSTANCE, 4.0, -8.0)
    pictures = ("camera.jpg", "still.jpg?w=320&h=240&hfov=78&pitch=0&q=95")

    def seen(picture: str) -> np.ndarray:
        """The middle of a level picture of the first drone's: over there, the other or the sky's edge."""
        url = f"http://127.0.0.1:{API_PORT}/vehicles/{first}/{picture}"
        with urllib.request.urlopen(url, timeout=15) as response:
            image = cv2.imdecode(np.frombuffer(response.read(), np.uint8), cv2.IMREAD_COLOR)
        return image[118:123, 150:171].astype(int).reshape(-1, 3)

    alone = [seen(p) for p in pictures]
    spawn(INSTANCE + 1, 6.0, -8.0)
    deadline = time.time() + 10
    for picture, before in zip(pictures, alone, strict=True):
        after = seen(picture)
        while np.abs(after - before).max() < 20 and time.time() < deadline:
            time.sleep(0.1)  # until a tick with the new drone in it has been drawn
            after = seen(picture)
        grey = float((after.max(axis=1) - after.min(axis=1)).max())
        check(np.abs(after - before).max() >= 20 and grey < 40, f"{picture}: the other drone, grey ({grey:.0f})")


def check_field(sim: str, still: str, tiles_dir: Path) -> None:
    """A scan of bare ground: no solid tile, and a world all the same, seen, flown in and landed on."""
    index = json.loads((tiles_dir / "index.json").read_text())
    check(index["tiles"] == [] and not list(tiles_dir.glob("*.jshape")), f"nothing stands in the field: {index}")
    done = subprocess.run(
        [still, "--tiles", str(tiles_dir), "--out", str(tiles_dir), "--size", "64x64"],
        input="field.jpg,0,0,-20,0,-90,0\n",
        capture_output=True,
        text=True,
        timeout=60,
        check=False,
    )
    check(done.returncode == 0, f"survey_still over the field: {done.stderr[-600:]}")
    seen = cv2.imread(str(tiles_dir / "field.jpg"))
    check(seen is not None and np.abs(seen[32, 32].astype(int) - FIELD_BGR).max() < 25, "the field's own colour")
    with flying(sim, tiles_dir) as up:
        if up:
            hits = mission_hits([(10.0, 5.0, 40.0), (10.0, 5.0, -5.0)])
            check(len(hits) == 1 and abs(hits[0][2] - 3.5) < 0.02, f"the field is solid at its height: {hits}")
            check(not mission_hits([(-20.0, 5.0, 12.0), (20.0, 5.0, 12.0)]), "and clear above it")
            check(not mission_hits([(-400.0, 5.0, 12.0), (400.0, 5.0, 12.0)]), "and to a path that only crosses it")
            rest = drop_on_roof(-8.0, 4.0, 6.0) - 3.0
            check(0.0 < rest < 0.3, f"a drone comes down on the field ({rest:.2f} m above it)")
            with urllib.request.urlopen(f"http://127.0.0.1:{API_PORT}/vehicles", timeout=15) as response:
                found = json.loads(response.read().decode())
            contacts = [(v["static_contacts"], v["building_contacts"]) for v in found]
            check(len(contacts) == 1 and contacts[0][0] > 0 and contacts[0][1] == 0, f"it landed: {contacts}")
    with flying(sim, tiles_dir) as up:
        if up:
            check_company()


def drop_on_roof(east: float, north: float, above: float) -> float:
    """Where a vehicle comes to rest that starts under a roof, climbs ``above`` metres and cuts its
    motors. Contact is one-sided: it leaves through the back of the roof, and only a roof that faces
    outward holds it when it falls. Nothing steers it, so it must start from level ground."""
    spawn(INSTANCE, north, east)
    height, still, motors = 0.0, 0, 1700
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.settimeout(5)
        for frame in range(400 * 20):  # simulated seconds, at 400 Hz
            sock.sendto(struct.pack("<HHI16H", 18458, 400, frame, *[motors] * 16), ("127.0.0.1", 9002 + 10 * INSTANCE))
            before, height = height, -json.loads(sock.recv(2048))["position"][2]
            if height > above:
                motors = 1000
            still = still + 1 if frame > 400 and abs(height - before) < 1e-4 else 0
            if still > 200:
                break
    return height


@contextlib.contextmanager
def flying(sim: str, tiles_dir: Path) -> Iterator[bool]:
    """skysim over a tiles directory; whether it answers."""
    # No docks: a vehicle's own clears whatever building stands over its start. A level camera.
    command = [sim, "--vehicles", "0", "--base-instance", str(INSTANCE), "--dock-markers", "0"]
    command += ["--time-mode", "interactive", "--camera-fps", "10", "--camera-size", "320x240"]
    command += ["--camera-pitch", "0", "--camera-threads", "2"]
    command += ["--api-port", str(API_PORT), "--rtsp-port", "0", "--tiles", str(tiles_dir)]
    proc = subprocess.Popen(command, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        deadline = time.time() + 30
        up = False
        while not up and proc.poll() is None and time.time() < deadline:
            try:
                urllib.request.urlopen(f"http://127.0.0.1:{API_PORT}/metrics", timeout=2).close()
                up = True
            except (urllib.error.URLError, ConnectionError):
                time.sleep(0.2)
        check(up, "skysim answers")
        yield up
    finally:
        proc.send_signal(signal.SIGTERM)
        try:
            check(proc.wait(timeout=10) == 0, "skysim clean shutdown")
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()
            check(False, "skysim stops")


def down(x: float, y: float, ground: float) -> float | None:
    """What a drop from 40 m to 1.5 m above the ground meets."""
    hits = mission_hits([(x, y, 40.0), (x, y, ground + 1.5)])
    return hits[0][2] if hits else None


def check_works(sim: str, tiles_dir: Path, tiles: dict[str, Ground]) -> None:
    places = np.concatenate([np.stack([*t.places(), t.z], -1).reshape(-1, 3) for t in tiles.values()])
    x, y, z = places[np.isfinite(places[:, 2])].T
    halls = (x > HALLS[0][0]) & (x < HALLS[1][1]) & (y > HALLS_SOUTH + 1) & (y < HALLS_NORTH)
    terrace = (y > TERRACE[0] + 3) & (y < 59) & (np.abs(x) < 59)
    for what, where, height in (("under the halls", halls, 0.0), ("on the terrace", terrace, TERRACE[1])):
        worst = float(np.abs(z[where] - height).max())
        check(where.sum() > 5000 and worst < 0.5, f"the ground {what} is at {height} m ({worst:.2f} off)")
    with flying(sim, tiles_dir) as up:
        for west, east, roof in HALLS if up else ():
            for north in (HALLS_SOUTH + 1.5, -20.3, HALLS_NORTH - 1.5):
                hit = down((west + east) / 2 + 0.3, north, 0.0)
                check(hit is not None and abs(hit - roof) < 0.2, f"the {roof} m hall is solid at north {north}: {hit}")
        if up:
            check(down(-30.2, 45.3, TERRACE[1]) is None, "the terrace is no building")
            west, east, roof = HALLS[0]
            rest = drop_on_roof((west + east) / 2, (HALLS_SOUTH + HALLS_NORTH) / 2, roof + 2.0) - roof
            check(0.0 < rest < 0.3, f"a drone lands on the hall and stays there ({rest:.2f} m above its roof)")


def check_solid(sim: str, tiles_dir: Path, zero: float) -> None:
    index = json.loads((tiles_dir / "index.json").read_text())
    count = sum(t["triangles"] for t in index["tiles"])
    # The building's 1 392 triangles and the spike's few.
    check(10 <= count <= 80, f"the building and the spike are a few flat triangles ({count})")
    with flying(sim, tiles_dir) as up:
        if up:
            probe_box(zero)


def probe_box(zero: float) -> None:
    west, east, south, north = BOX
    for x in (west + 0.05, 9.7, 14.2, 18.6, east - 0.05):
        for y in (south + 0.05, -2.3, 0.4, 3.7, north - 0.05):
            z = down(x, y, float(ground_z(x, y)) - zero)
            check(z is not None and abs(z - (BOX_TOP - zero)) < 0.02, f"flat roof at {x}, {y}: {z}")
    for x, y in ((west - 0.05, 0.4), (east + 0.05, 0.4), (14.2, south - 0.05), (14.2, north + 0.05)):
        check(down(x, y, float(ground_z(x, y)) - zero) is None, f"nothing 5 cm outside the roof's edge at {x}, {y}")
    for name, (x, y, z), _ in wall_points(0.05):
        if name == "roof":
            continue
        side = WALLS[name][1]
        hits = mission_hits([(x + 30.0 * side[0], y + 30.0 * side[1], z - zero), (x - side[0], y - side[1], z - zero)])
        off = abs((hits[0][0] - x) * side[0] + (hits[0][1] - y) * side[1]) if hits else None
        check(off is not None and off < 0.02, f"flat {name} wall at {x}, {y}, {z}: {off} m off")
    middle = ((LOOSE[0] + LOOSE[1]) / 2 + 0.1, (LOOSE[2] + LOOSE[3]) / 2 + 0.1)
    check(down(*middle, float(ground_z(*middle)) - zero) is None, "no loose piece in the solid mesh")
    check(
        all(down(x, y, float(ground_z(x, y)) - zero) is None for x, y in ((-18.0, 10.0), (34.0, 15.0))),
        "no ground in the solid mesh",
    )
    top = down(*SPIKE, float(ground_z(*SPIKE)) - zero)
    check(top is not None and top > 3.0, f"the spike the camera shows can be hit ({top})")


# ---------------------------------------------------------------------------- picture against solid

FRAME, HFOV_DEG = (640, 480), 73.7
POSES = {  # north, east, down, yaw, pitch: every wall, the roof and the ground, near and far, steep and flat
    "south": (-38.0, 14.0, -16.0, 0.0, -20.0),
    "north_east": (36.0, 44.0, -22.0, 225.0, -28.0),
    "west": (4.0, -34.0, -14.0, 95.0, -15.0),
    "above": (0.0, 6.0, -40.0, 0.0, -90.0),
}


def pixel_rays(pose: tuple[float, ...], x: np.ndarray, y: np.ndarray) -> np.ndarray:
    """Unit ENU rays through the centres of pixels."""
    yaw, pitch = math.radians(pose[3]), math.radians(pose[4])
    ahead = np.array([math.cos(pitch) * math.sin(yaw), math.cos(pitch) * math.cos(yaw), math.sin(pitch)])
    right = np.array([math.cos(yaw), -math.sin(yaw), 0.0])
    focal = FRAME[0] / 2 / math.tan(math.radians(HFOV_DEG) / 2)
    u, v = (x + 0.5 - FRAME[0] / 2) / focal, (y + 0.5 - FRAME[1] / 2) / focal
    rays = ahead + u[:, None] * right - v[:, None] * np.cross(right, ahead)
    return rays / np.linalg.norm(rays, axis=1)[:, None]


def check_picture(still: str, world: Path, frames: Path, zero: float) -> None:
    poses = "".join(f"{name}.jpg,{','.join(map(str, pose))},0\n" for name, pose in POSES.items())
    command = [still, "--tiles", str(world), "--out", str(frames), "--size", "{}x{}".format(*FRAME)]
    command += ["--hfov", str(HFOV_DEG), "--threads", "2", "--quality", "95", "--distances", "6"]
    done = subprocess.run(command, input=poses, capture_output=True, text=True, timeout=120, check=False)
    check(done.returncode == 0, f"survey_still --distances: {done.stderr[-600:]}")
    if done.returncode != 0:
        return
    west, east, south, north = BOX
    apart: dict[str, list[np.ndarray]] = {}
    for name, pose in POSES.items():
        rows = np.genfromtxt(frames / f"{name}.distances.csv", delimiter=",", skip_header=1)
        x, y, picture, solid = rows.T
        check(bool(np.isfinite(solid).all()), f"{name}: something solid behind every pixel of the scan")
        points = np.array([pose[1], pose[0], -pose[2]]) + pixel_rays(pose, x, y) * picture[:, None]
        image = cv2.imread(str(frames / f"{name}.jpg")).astype(float)
        px, py, pz = points.T
        # A step away from every edge, so that a pixel is one thing's alone.
        in_x, in_y = (px > west + 0.5) & (px < east - 0.5), (py > south + 0.5) & (py < north - 0.5)
        up = (pz + zero > ground_z(px, py) + 0.7) & (pz + zero < BOX_TOP - 0.3)
        # Where the model has no ground and the solid has: seen there too, in the colours round it.
        in_hole = (px > HOLE[0] + 0.6) & (px < HOLE[1] - 0.6) & (py > HOLE[2] + 0.6) & (py < HOLE[3] - 0.6)
        near_hole = (px > HOLE[0] - 1) & (px < HOLE[1] + 1) & (py > HOLE[2] - 1) & (py < HOLE[3] + 1)
        parts: dict[str, tuple[np.ndarray, tuple[int, int, int] | None]] = {
            "roof": (in_x & in_y & (np.abs(pz + zero - BOX_TOP) < 0.05), ROOF_BGR),
            "south wall": (in_x & up & (np.abs(py - south) < 0.05), WALLS["south"][0]),
            "north wall": (in_x & up & (np.abs(py - north) < 0.05), WALLS["north"][0]),
            "west wall": (in_y & up & (np.abs(px - west) < 0.05), WALLS["west"][0]),
            "east wall": (in_y & up & (np.abs(px - east) < 0.05), WALLS["east"][0]),
            "ground": ((np.abs(pz + zero - ground_z(px, py)) < 0.05) & ~near_hole, None),
            "hole in the ground": (in_hole, None),
        }
        for part, (where, colour) in parts.items():
            if not where.any():
                continue
            apart.setdefault(part, []).append(np.abs(picture - solid)[where])
            seen = image[y[where].astype(int), x[where].astype(int)]
            if part == "hole in the ground":
                level = float(np.abs(pz + zero - ground_z(px, py))[where].max())
                check(level < 0.15, f"{name}: the ground in the hole is seen at its own height: {level:.2f} m off")
            elif colour is not None:
                worst = float(np.abs(np.median(seen, axis=0) - colour).max())
                share = float((np.abs(seen - colour).max(axis=1) < 40).mean())
                check(worst < 12 and share > 0.95, f"{name}: the {part} is {colour}: {worst:.0f} off, {share:.2f} of it")
            else:
                # The middles of the 6 m squares; elsewhere two colours may share a pixel.
                middle = np.abs((points[where][:, :2] - (WEST, SOUTH)) % 6.0 - 3.0).max(axis=1) < 2.0
                want = np.array([ground_bgr(*p) for p in points[where][middle][:, :2]]).reshape(-1, 3)
                share = float((np.abs(seen[middle] - want).max(axis=1) < 40).sum() / max(1, middle.sum()))
                check(share > 0.9, f"{name}: the ground has its own colours ({share:.2f})")
    for part in ("roof", "south wall", "north wall", "west wall", "east wall", "ground", "hole in the ground"):
        off = np.concatenate(apart.get(part, [np.empty(0)]))
        enough = 30 if part == "hole in the ground" else 100  # 3 m of it, every sixth pixel
        check(len(off) >= enough, f"the pictures show the {part} ({len(off)} pixels)")
        if len(off):
            middle, most = float(np.median(off)), float(np.percentile(off, 95))
            print(f"{part}: picture and solid {middle:.3f} m apart, 95 % within {most:.3f} m ({len(off)} pixels)")
            check(middle < 0.03 and most < 0.12, f"the {part} is solid where it is seen: {middle:.3f} m, {most:.3f} m")


def box_on_path(params: dict, camera: dict, zero: float) -> float | None:
    """How far the building is from the vehicle, if it stands in the 20 m wide path at its height."""
    if params["altitude_m"] > BOX_TOP - zero:
        return None
    a, nearest = math.radians(params["heading_deg"]), None
    for cross in np.arange(-10.0, 10.1, 0.5):
        x = camera["east"] + cross * math.cos(a)
        y = camera["north"] - cross * math.sin(a)
        enter, leave = 0.0, params["distance_m"] + 60.0
        for at, step, low, high in ((x, math.sin(a), BOX[0], BOX[1]), (y, math.cos(a), BOX[2], BOX[3])):
            ends = sorted(((low - at) / step, (high - at) / step)) if abs(step) > 1e-9 else (-1e9, 1e9)
            enter, leave = max(enter, ends[0]), min(leave, ends[1])
        if enter < leave:
            away = math.hypot(enter, cross)
            nearest = away if nearest is None else min(nearest, away)
    return nearest


def check_looks(still: str, world: Path, out: Path, name: str, zero: float) -> None:
    command = [sys.executable, str(REPO / "tools" / "guardian" / "guardian_looks.py"), "--scan", str(world)]
    command += ["--out", str(out), "--looks", "12", "--survey-still", still]
    done = subprocess.run(command, capture_output=True, text=True, timeout=120, check=False)
    check(done.returncode == 0, f"guardian_looks.py --scan: {done.stderr[-600:]}")
    if done.returncode != 0:
        return
    records = [json.loads(line) for line in (out / "labels.jsonl").read_text().splitlines()]
    check(len(records) == 12, f"twelve records: {len(records)}")
    met = 0
    for record in records:
        what = record["look_id"]
        frame = cv2.imread(str(out / record["frame"]))
        check(frame is not None and frame.shape == (720, 1280, 3), f"{what}: the frame")
        check(record["scan_id"] == name, f"{what}: the scan's id: {record.get('scan_id')}")
        hazards, want = record["hazards"], box_on_path(record["params"], record["context"]["camera_ned_m"], zero)
        check(all(h["id"] is None and h["kind"] is None for h in hazards), f"{what}: no made-up name: {hazards}")
        if want is not None:
            # Something nearer may stand in the way too (the spike), nothing further off.
            check(len(hazards) == 1 and hazards[0]["distance_m"] < want + 0.3, f"{what}: {want:.1f} m: {hazards}")
            met += len(hazards) == 1 and abs(hazards[0]["distance_m"] - want) < 0.3
        elif record["params"]["altitude_m"] > BOX_TOP - zero + 0.2:
            check(not hazards, f"{what}: nothing stands as high as it flies: {hazards}")
    check(met >= 3, f"looks with the building on their path say how far it is ({met})")


def main() -> int:
    sim, cooker_bin, still = sys.argv[1:4]
    ob, st = load("osm_buildings"), load("scan_tiles")
    draco = load_draco()
    prims, pages = yard()
    triangles = sum(len(p.faces) for p in prims)
    origin = f"{ORIGIN_LAT},{ORIGIN_LON}"

    def run(command: list[str], what: str) -> str:
        done = subprocess.run(command, capture_output=True, text=True, timeout=300, check=False)
        check(done.returncode == 0, f"{what}: {done.stdout[-600:]} {done.stderr[-600:]}")
        return done.stdout

    def cook(model: Path, out: Path, *options: str) -> str:
        command = [sys.executable, str(COOKER_DIR / "scan_world.py"), str(model), str(out)]
        return run([*command, "--tile-cooker", cooker_bin, *options], f"scan_world.py {model.name} {options}")

    with tempfile.TemporaryDirectory(prefix="skysim_scan_world_") as tmp_name:
        tmp = Path(tmp_name)
        model, world = tmp / "made-up yard.glb", tmp / "world"
        write_glb(model, st, prims, pages, draco)
        print(f"made-up yard: {triangles} triangles, {len(prims)} primitives, Draco: {draco is not None}")

        # Today's ground height, on the model without its loose pieces.
        whole = prims[:-1]
        verts = [v for p in whole for v in p.verts]
        base = np.cumsum([0] + [len(p.verts) for p in whole])
        faces = [(a + b, a + c, a + d) for a, p in zip(base, whole, strict=False) for b, c, d in p.faces]
        zero = st.ground_level(verts, faces)

        out = cook(model, world, "--origin", origin)
        print(out.strip())
        if FAILURES:
            return report()
        name = "made-up_yard"
        check("cm per texel" in out and "MB in memory with mip levels" in out, "the counts are printed")
        scans = json.loads((world / "scans.json").read_text())
        entry = scans["scans"][0]
        check(scans["version"] == 1 and len(scans["scans"]) == 1 and entry["id"] == name, f"scans.json: {scans}")
        tile_names = [f"{name}_m1_m1", f"{name}_m1_0", f"{name}_0_m1", f"{name}_0_0"]
        check(sorted(entry["tiles"]) == sorted(tile_names), f"scans.json's tiles: {entry['tiles']}")
        lo, hi = entry["bounds_ned"]["min"], entry["bounds_ned"]["max"]
        want = [SOUTH, WEST, -(BOX_TOP - zero), NORTH, EAST, -(ground_z(WEST, SOUTH) - zero)]
        check(max(abs(a - b) for a, b in zip(lo + hi, want, strict=True)) < 0.05, f"bounds {lo} {hi}, not {want}")
        files = sorted(p.name for p in world.iterdir())
        solids = [t["file"] for t in json.loads((world / "index.json").read_text())["tiles"]]
        layers = [f"scan_{t}{kind}" for t in tile_names for kind in (".ground", ".visual")]
        check(files == sorted([*layers, *solids, "index.json", "scans.json"]), f"the tiles directory: {files}")
        expected = {f"scan_{name}_m1_m1.jshape", f"scan_{name}_0_m1.jshape", f"scan_{name}_0_0.jshape"}
        check(set(solids) == expected, f"solid tiles where something stands: {solids}")
        index = json.loads((world / "index.json").read_text())
        check(index["origin_wgs84"] == [ORIGIN_LAT, ORIGIN_LON, 0.0], f"the anchor is the origin: {index}")

        visual = {t: Visual(world / f"scan_{t}.visual", name) for t in tile_names}
        check_visual(visual, zero, triangles)
        check_texels(visual, zero, 5.0)
        check_ground({t: Ground(world / f"scan_{t}.ground", name) for t in tile_names}, zero)
        check_solid(sim, world, zero)
        check_picture(still, world, tmp / "frames", zero)
        check_looks(still, world, tmp / "looks", name, zero)

        # Wide joined roofs on the scan's rim are buildings, a terrace on it is ground.
        model = tmp / "works.glb"
        write_glb(model, st, *works(), None)
        cook(model, tmp / "works", "--origin", origin, "--ground-z", str(DATUM_M))
        grounds = {p.name: Ground(p, "works") for p in sorted((tmp / "works").glob("scan_works_*.ground"))}
        check_works(sim, tmp / "works", grounds)

        # Nothing but ground.
        model = tmp / "field.glb"
        write_glb(model, st, *field(), None)
        cook(model, tmp / "field", "--origin", origin, "--ground-z", str(DATUM_M))
        check_field(sim, still, tmp / "field")
        model = tmp / "made-up yard.glb"

        # Again into the same directory, now as an ODM project with its coords.txt and an OBJ beside the
        # GLB: another id, coarser, about the anchor of a map whose one prism in the yard gives way
        # and whose other stays.
        project = tmp / "project"
        (project / "odm_texturing").mkdir(parents=True)
        (project / "odm_georeferencing").mkdir()
        (project / "odm_texturing" / "odm_textured_model_geo.glb").write_bytes(model.read_bytes())
        (project / "odm_texturing" / "odm_textured_model_geo.obj").write_text("v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n")
        e0, n0, zone, _ = st.latlon_to_utm(ORIGIN_LAT, ORIGIN_LON)
        (project / "odm_georeferencing" / "coords.txt").write_text(f"WGS84 UTM {zone}N\n{e0:.4f} {n0:.4f}\n")
        prisms = tmp / "prisms"
        prisms.mkdir()
        lat = ORIGIN_LAT - math.degrees(100.0 / ob.EARTH_RADIUS_M)  # the yard is 100 m north of it
        for tile, x in (("tile_m1_0.obj", -20.0), ("tile_0_0.obj", 200.0)):
            with (prisms / tile).open("w") as f:
                ob.emit_prism(f, 0, [(x, 95.0), (x + 8.0, 95.0), (x + 8.0, 105.0), (x, 105.0)], 10.0)
        (prisms / "anchor.json").write_text(json.dumps({"origin_wgs84": [lat, ORIGIN_LON, 7.0], "tile_size_m": 250.0}))
        out = cook(project, world, "--id", "second", "--texel-cm", "20", "--buildings", str(prisms))
        check("1 of 2 footprints replaced" in out, f"the prism in the yard is replaced: {out}")
        files = sorted(p.name for p in world.iterdir())
        check(not any(name in f for f in files), f"nothing of the first cook is left: {files}")
        check("tile_0_0.jshape" in files and "tile_m1_0.jshape" not in files, f"one prism is kept: {files}")
        index = json.loads((world / "index.json").read_text())
        check(
            abs(index["origin_wgs84"][0] - lat) < 1e-7 and index["origin_wgs84"][2] == 7.0, "the map's anchor is used"
        )
        entry = json.loads((world / "scans.json").read_text())["scans"][0]
        check(abs(entry["bounds_ned"]["min"][0] - (100 + SOUTH)) < 0.05, f"the yard is 100 m north: {entry}")
        coarse = {t: Visual(world / f"scan_{t}.visual", "second") for t in entry["tiles"]}
        check(len(coarse) == 2, f"the yard is on two tiles now: {entry['tiles']}")
        check_texels(coarse, zero, 20.0)

        # No texture, or an OBJ: byte for byte the two steps of today.
        flat = tmp / "flat.glb"
        write_glb(flat, st, prims, pages, None, textured=False)
        obj = tmp / "flat.obj"
        with obj.open("w") as f:
            first = 1
            for prim in prims:
                f.writelines(f"v {x:.4f} {y:.4f} {z:.4f}\n" for x, y, z in to_model(st, prim.verts))
                f.writelines(f"f {a + first} {b + first} {c + first}\n" for a, b, c in prim.faces)
                first += len(prim.verts)
        for source in (flat, obj):
            today, ours = tmp / f"{source.name}_today", tmp / f"{source.name}_world"
            step = [sys.executable, str(COOKER_DIR / "scan_tiles.py"), str(tmp / f"{source.name}_obj")]
            run(
                [*step, "--lat", str(ORIGIN_LAT), "--lon", str(ORIGIN_LON), "--scan", f"{source}@{origin}"],
                "scan_tiles.py",
            )
            objs = sorted(str(p) for p in (tmp / f"{source.name}_obj").glob("*.obj"))
            run([cooker_bin, str(today), "--anchor", f"{origin},0", *objs], "tile_cooker")
            (ours).mkdir()
            (ours / "scan_old_0_0.visual").write_bytes(b"left by an earlier cook")
            cook(source, ours, "--origin", origin)
            theirs = {p.name: p.read_bytes() for p in today.iterdir()}
            check(
                len(theirs) > 1 and {p.name: p.read_bytes() for p in ours.iterdir()} == theirs,
                f"{source.name} cooks as today: {sorted(theirs)} and {sorted(p.name for p in ours.iterdir())}",
            )
    return report()


def load_draco() -> types.ModuleType | None:
    try:
        import DracoPy  # type: ignore[import-not-found]  # optional
    except ImportError:
        return None
    return DracoPy


def report() -> int:
    if FAILURES:
        print(f"scan_world: {len(FAILURES)} of {CHECKS[0]} checks failed")
        return 1
    print(f"scan_world: all {CHECKS[0]} checks passed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
