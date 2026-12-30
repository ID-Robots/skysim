#!/usr/bin/env python3
"""A dock is open ground (TASK-3069): no building stands on it, for the cameras or the vehicle.

On dev a SITL with e-ArUco precision landing came back over "dock 1" at 30 m and found no marker:
dev's world has an 8 m OSM block standing over that dock, and the marker is a decal on the ground,
so the camera saw the block's roof. This flies the same case end to end. It cooks a 60 x 60 m,
8 m block over the spawn point (the vehicle's dock), starts skysim on it with the pilot camera at
1920x1080 and HFOV 81 and a downward rangefinder, and flies one vehicle with a fake SITL in JSON
lockstep (tests/dock_marker_smoke.py's), the gimbal straight down:
  - from 30 m, 10 m and 3 m camera.jpg (the pilot camera, its ground cache) and still.jpg?gimbal=1
    decode the marker with cv2.aruco (228, or below 10 m 228 or 11, by OpenCV generation);
  - from 30 m the rangefinder reads the ground (30 m), not the roof (22 m);
  - the dock moved by POST /camera/dock 15 m east and 12 m south of the vehicle (the RTL approach,
    off to the side) is open ground too: the marker decodes where the camera model puts it;
  - the vehicle lets down onto the dock, through where the roof was, and rests on the ground.
Then the same over a survey scan (TASK-4134) whose ground is 3 m below z = 0: the vehicle spawns on it,
its dock lies on it, the rangefinder and both cameras see it (its photo round the marker, no slab at
z = 0 and none of the block), and landing on it is no building strike.
Exits 77 (skipped) without OpenCV's aruco module.

Usage: python3 tests/dock_clearing_smoke.py <path-to-skysim> <path-to-tile_cooker> [--frames DIR] [--quick]
"""
from __future__ import annotations

import argparse
import importlib.util
import json
import math
import os
import struct
import subprocess
import sys
import tempfile
import time
import urllib.error
import urllib.request
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
# tests/dock_marker_smoke.py's FakeSitl, API helpers and detector.
import dock_marker_smoke as dms

API_PORT = 18720
INSTANCE = 89
WIDTH, HEIGHT, HFOV = 1920, 1080, 81.0
BLOCK_HALF_M, BLOCK_HEIGHT_M = 30.0, 8.0
FAILURES: list[str] = []


def check(cond: bool, what: str) -> None:
    print(f"dock_clearing_smoke: {'ok  ' if cond else 'FAIL'} {what}", flush=True)
    if not cond:
        FAILURES.append(what)


def cook_block(cooker: str, work: str) -> str:
    """One closed box over the origin, as tools/cooker/pretile.py writes them, cooked into tiles."""
    spec = importlib.util.spec_from_file_location("pretile", os.path.join(HERE, "..", "tools", "cooker", "pretile.py"))
    pretile = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(pretile)
    obj = os.path.join(work, "block.obj")
    with open(obj, "w") as fh:
        pretile.emit_box(fh, 0, -BLOCK_HALF_M, BLOCK_HALF_M, -BLOCK_HALF_M, BLOCK_HALF_M, 0.0, BLOCK_HEIGHT_M)
    tiles = os.path.join(work, "tiles")
    run = subprocess.run([cooker, tiles, obj], capture_output=True, text=True, timeout=120, check=False)
    check(run.returncode == 0, f"tile_cooker: an {BLOCK_HEIGHT_M:g} m block over the dock {run.stderr.strip()}")
    return tiles


def skysim(sim: str, tiles: str, log) -> subprocess.Popen:
    return subprocess.Popen(
        [sim, "--vehicles", "0", "--base-instance", str(INSTANCE), "--time-mode", "interactive",
         "--api-port", str(API_PORT), "--rtsp-port", "0", "--tiles", tiles, "--rangefinders", "1",
         "--camera-fps", "10", "--camera-size", f"{WIDTH}x{HEIGHT}", "--camera-fov", str(HFOV),
         "--straggler-timeout", "10"], stdout=log, stderr=subprocess.STDOUT)


def picture(path: str, frames: str | None, name: str, flags: int = dms.cv2.IMREAD_GRAYSCALE):
    """A JPEG from skysim, as grey unless told otherwise; kept under `frames` as `name` when asked to."""
    for _ in range(5):  # a cold frame can outlast camera.jpg's wait: ask again
        try:
            with urllib.request.urlopen(f"http://127.0.0.1:{API_PORT}{path}", timeout=60) as resp:
                data = resp.read()
            break
        except urllib.error.HTTPError:
            time.sleep(0.5)
    else:
        return None
    if frames:
        with open(os.path.join(frames, name), "wb") as fh:
            fh.write(data)
    image = dms.cv2.imdecode(dms.np.frombuffer(data, dms.np.uint8), flags)
    return image


def fresh_camera(after_s: float = 0.6) -> None:
    """Let the pilot camera draw from the pose just reached (it draws at 10 fps)."""
    time.sleep(after_s)


def dock_seen(frames: str | None, tag: str, ids: tuple[int, ...],
              want: tuple[float, float] | None = None) -> list[dict]:
    """Decodes camera.jpg and still.jpg; for each, the IDs found and the centre of the first of `ids`.
    `want`: where a dock that was just moved must be."""
    out = []
    for kind, path in (("camera", f"/instances/{INSTANCE}/camera.jpg"),
                       ("still", f"/instances/{INSTANCE}/still.jpg?w={WIDTH}&h={HEIGHT}&hfov={HFOV}&gimbal=1&q=95")):
        # The pilot camera's first frame from a new pose can be a cold one (its ground cache puts
        # tiles off, and the landing camera switches its size near the dock): it refines the
        # picture over the next frames, so it gets a few. On a busy machine its first can also be one
        # from before the dock was moved (`want`). A still is drawn whole every time.
        # OpenCV's default DetectorParameters as aruco_landing uses them, then
        # minMarkerDistanceRate 0.04, the setting docs/DOCK_MARKER.md finds the inner marker with:
        # either decodes a marker that is in sight, and neither a roof.
        found: dict = {}
        hit = None
        grey = None
        rate = None
        for _ in range(6 if kind == "camera" else 1):
            grey = picture(path, frames, f"{kind}_{tag}.jpg")
            for rate in (None, 0.04):
                found = dms.detect(grey, rate) if grey is not None else {}
                hit = next((i for i in ids if i in found), None)
                if hit is not None:
                    break
            if hit is not None and (want is None or math.dist(found[hit].mean(axis=0), want) < 25.0):
                break
            time.sleep(0.5)
        centre = found[hit].mean(axis=0).tolist() if hit is not None else None
        note = "" if rate is None else f" (minMarkerDistanceRate {rate})"
        if hit is None and grey is not None:
            h, w = grey.shape
            middle = grey[h // 2 - 40:h // 2 + 40, w // 2 - 40:w // 2 + 40]
            note = f" (picture {w}x{h}, mean {grey.mean():.0f}, middle {middle.mean():.0f})"
            if kind == "camera":
                note += f" camera {json.dumps(dms.api(API_PORT, 'GET', f'/instances/{INSTANCE}/camera').get('now'))}"
        out.append({"kind": kind, "ids": sorted(found), "centre": centre, "note": note})
    return out


SCAN_GROUND_M = -3.0
SCAN_PHOTO_BGR = (190, 80, 50)


def scan_tiles(cooker: str, work: str) -> str:
    """The block as a survey scan's one tile, in format v1 (docs/SCAN_WORLD.md): 120 x 120 m of level
    ground 3 m below z = 0, photographed blue all over."""
    tiles = os.path.join(work, "scan_tiles")
    pretile_obj = os.path.join(work, "scan_smoke_0_0.obj")
    os.rename(os.path.join(work, "block.obj"), pretile_obj)
    run = subprocess.run([cooker, tiles, pretile_obj], capture_output=True, text=True, timeout=120, check=False)
    check(run.returncode == 0, f"tile_cooker: the block as a scan's tile {run.stderr.strip()}")

    def save(name: str, magic: bytes, body: bytes) -> None:
        data = magic + struct.pack("<I64s", 1, b"smoke") + body
        with open(os.path.join(tiles, name), "wb") as fh:
            fh.write(data + struct.pack("<I", zlib.crc32(data)))

    save("scan_smoke_0_0.ground", b"SKYG", struct.pack("<ddfII", -60.0, -60.0, 1.0, 121, 121)
         + dms.np.full(121 * 121, SCAN_GROUND_M, "<f4").tobytes())
    levels = b""
    sides = (64, 32, 16, 8, 4)
    for side in sides:
        _, jpeg = dms.cv2.imencode(".jpg", dms.np.full((side, side, 3), SCAN_PHOTO_BGR, dms.np.uint8))
        levels += struct.pack("<I", jpeg.size) + jpeg.tobytes()
    down = -SCAN_GROUND_M
    corners = [(-60.0, -60.0, down, 0.0, 1.0), (-60.0, 60.0, down, 1.0, 1.0), (60.0, 60.0, down, 1.0, 0.0),
               (60.0, -60.0, down, 0.0, 0.0)]
    save("scan_smoke_0_0.visual", b"SKYV", struct.pack("<fIII", 200.0, 4, 2, 1)
         + b"".join(struct.pack("<5f", *c) for c in corners) + struct.pack("<8I", 0, 1, 2, 0, 0, 2, 3, 0)
         + struct.pack("<3I", sides[0], sides[0], len(sides)) + levels)
    return tiles


def over_a_scan(args: argparse.Namespace, work: str) -> None:
    tiles = scan_tiles(args.cooker, work)
    with open(os.path.join(args.frames or work, "skysim_scan.log"), "w") as log:
        proc = skysim(args.sim, tiles, log)
    sitl = None
    try:
        check(dms.wait_up(API_PORT, proc), "skysim up on a scan's tiles")
        dms.api(API_PORT, "POST", "/vehicles", json.dumps({"instance": INSTANCE}).encode())
        vehicles = dms.listed(API_PORT, 1)
        height = -vehicles[0]["pos_ned"][2] if vehicles else None
        check(height is not None and SCAN_GROUND_M < height < SCAN_GROUND_M + 0.3,
              f"vehicle spawned standing on the scanned ground ({height} m)")
        dock = dms.api(API_PORT, "GET", f"/instances/{INSTANCE}/camera/dock")
        check(dock["pose"]["down_m"] == -SCAN_GROUND_M, f"its dock lies on it (down {dock['pose']['down_m']} m)")
        sitl = dms.FakeSitl(9002 + 10 * INSTANCE)
        sitl.start()
        check(sitl.hold(10.0 + SCAN_GROUND_M), "hovering 10 m over the dock")
        fresh_camera()
        rng = (sitl.snapshot() or {}).get("rng_1")
        check(rng is not None and abs(rng - 10.0) < 0.3, f"the rangefinder reads the scanned ground at 10 m ({rng})")
        for seen in dock_seen(args.frames, "scan_10m", (228, 11)):
            check(seen["centre"] is not None, f"{seen['kind']} decodes the dock on it: {seen['ids']}{seen['note']}")
        for path in (f"/instances/{INSTANCE}/camera.jpg", f"/instances/{INSTANCE}/still.jpg?gimbal=1"):
            image = picture(path, None, "", dms.cv2.IMREAD_COLOR)
            if image is None:
                check(False, f"{path}: a picture of the photo beside the dock")
                continue
            h, w = image.shape[:2]
            beside = image[h // 2 - 10:h // 2 + 10, w // 4 - 10:w // 4 + 10].reshape(-1, 3).mean(axis=0)
            check(max(abs(beside - SCAN_PHOTO_BGR)) < 12, f"{path}: the photo beside the dock ({beside.round()})")
        # The fake SITL holds no height below z = 0: motors off half a metre above it, and down it drops.
        check(sitl.hold(0.5), "let down to 3.5 m over it")
        sitl.target = 0.0
        time.sleep(3.0)
        now = dms.listed(API_PORT, 1)[0]
        check(SCAN_GROUND_M < -now["pos_ned"][2] < SCAN_GROUND_M + 0.3, f"resting on it ({-now['pos_ned'][2]} m)")
        touches = (now["static_contacts"], now["building_contacts"])
        check(touches[0] > 0 and touches[1] == 0,
              f"a landing, not a building strike ({touches[0]} static, {touches[1]} building)")
    finally:
        if sitl is not None:
            sitl.done.set()
            sitl.join(timeout=5)
        check(dms.stop(proc) == 0, "skysim clean shutdown")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("sim")
    parser.add_argument("cooker")
    parser.add_argument("--frames", help="keep the pictures here")
    parser.add_argument("--quick", action="store_true",
                        help="30 m and the dock moved 15 m east only (the coverage build, whose -O0 renders are slow)")
    args = parser.parse_args()
    if not dms.HAVE_CV:
        print("dock_clearing_smoke: SKIP (no cv2.aruco)")
        return 77
    if args.frames:
        os.makedirs(args.frames, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="skysim_dock_clearing_") as work:
        tiles = cook_block(args.cooker, work)
        log_path = os.path.join(args.frames or work, "skysim.log")
        with open(log_path, "w") as log:
            proc = skysim(args.sim, tiles, log)
        sitl = None
        try:
            check(dms.wait_up(API_PORT, proc), "skysim up on the block's tiles")
            dms.api(API_PORT, "POST", "/vehicles", json.dumps({"instance": INSTANCE}).encode())
            check(len(dms.listed(API_PORT, 1)) == 1, "vehicle spawned on its dock, under the block")
            dock = dms.api(API_PORT, "GET", f"/instances/{INSTANCE}/camera/dock")
            check(abs(dock["pose"]["north_m"]) < 1e-6 and abs(dock["pose"]["east_m"]) < 1e-6,
                  "its dock is at the origin, in the middle of the block")
            f = WIDTH / 2 / math.tan(math.radians(HFOV / 2))
            sitl = dms.FakeSitl(9002 + 10 * INSTANCE)
            sitl.start()
            for height in (30.0,) if args.quick else (30.0, 10.0, 3.0):
                check(sitl.hold(height), f"hovering at {height:g} m over the dock")
                fresh_camera()
                state = sitl.snapshot() or {}
                if height == 30.0:
                    rng = state.get("rng_1")
                    check(rng is not None and abs(rng - 30.0) < 0.3,
                          f"the rangefinder reads the ground at 30 m ({rng}), not the roof at 22 m")
                ids = (228,) if height >= 30.0 else (228, 11)
                for seen in dock_seen(args.frames, f"{height:g}m", ids):
                    check(seen["centre"] is not None,
                          f"{seen['kind']} at {height:g} m decodes the dock: {seen['ids']}{seen['note']}")
            # The RTL approach from the side: the dock 15 m east, then 12 m south of the vehicle at 30 m,
            # moved there over the API (the clearing goes with it).
            if not args.quick:
                check(sitl.hold(30.0), "back at 30 m")
            for north, east in ((0.0, 15.0),) if args.quick else ((0.0, 15.0), (-12.0, 0.0)):
                moved = dms.api(API_PORT, "POST", f"/instances/{INSTANCE}/camera/dock",
                                json.dumps({"north_m": north, "east_m": east}).encode())
                check(moved["pose"]["east_m"] == east and moved["pose"]["north_m"] == north,
                      f"dock moved to N {north:g} E {east:g}")
                fresh_camera(1.0)
                s = sitl.snapshot() or {"position": [0.0, 0.0, -30.0]}
                n0, e0, d0 = s["position"]
                # Straight down, heading north: east is the picture's right, north its top.
                want = (WIDTH / 2 - 0.5 + (east - e0) * f / -d0, HEIGHT / 2 - 0.5 - (north - n0) * f / -d0)
                for seen in dock_seen(args.frames, f"30m_n{north:g}_e{east:g}", (228,), want):
                    c = seen["centre"]
                    off = math.dist(c, want) if c else None
                    check(c is not None and off < 25.0,
                          f"{seen['kind']} decodes the moved dock where it lies ({off and round(off, 1)} px off)")
            reset = dms.api(API_PORT, "DELETE", f"/instances/{INSTANCE}/camera/dock")
            check(reset["source"] == "home", "dock back home")
            # Down onto it: through where the block's roof was, to the ground.
            check(sitl.hold(1.0), "let down to 1 m over the dock, below the block's roof")
            sitl.target = 0.0
            time.sleep(3.0)
            s = sitl.snapshot()
            h = -s["position"][2] if s else None
            check(h is not None and abs(h) < 0.15, f"resting on the ground at the dock ({h})")
        finally:
            if sitl is not None:
                sitl.done.set()
                sitl.join(timeout=5)
            check(dms.stop(proc) == 0, "skysim clean shutdown")
        over_a_scan(args, work)
    if FAILURES:
        print(f"dock_clearing_smoke: {len(FAILURES)} failure(s)")
        return 1
    print("dock_clearing_smoke: all passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
