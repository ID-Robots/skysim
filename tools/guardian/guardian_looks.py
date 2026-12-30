#!/usr/bin/env python3
"""Guardian bench looks: render labelled frames of the scenes the open models fail (TASK-3153).

Reads the scene catalog (``scenes.json``: objects, positions, ground truth) and the parameter
sweep (``sweep.json``: light, altitude, camera pitch, heading, distance), plans the looks, and for
each one places the camera on the scene's flight path, renders the frame with ``survey_still`` —
the renderer behind the server's GET /instances/<n>/still.jpg and the pilot camera — and writes
beside it the scene's ground truth in the shape of the lake's label table:

* ``<look_id>.jpg`` — the frame;
* ``<look_id>.json`` — ``look_id, scene_type, params, hazards, mapped, expected_risk,
  expected_action, label_source="sim_truth"``, plus ``origin="bench"``, ``model_tag`` and a
  ``context`` block (camera pose, geotag, map features the Guardian would be given, renderer);
* ``labels.jsonl`` — every look's record, one per line, in plan order.

No simulator, no SITL and no model call: it only renders and labels.

    tools/guardian/guardian_looks.py --dry-run                      # 1 frame per scene, /dev/shm
    tools/guardian/guardian_looks.py --out build/guardian_looks     # the 200-look pilot set
    tools/guardian/guardian_looks.py --validate                     # catalog + sweep checks only
    tools/guardian/guardian_looks.py --scan world_tiles --out looks # a cooked survey scan's looks

``--scan`` takes a tiles directory cooked by ``tools/cooker/scan_world.py`` as the scene in place of
the catalog (TASK-4134): cameras all round the scan, the same sweep, frames and records. A scan
proves where something is solid and nothing else, so that is all its records say: a hazard is the
nearest solid point on the level path ahead, measured in the world a drone would hit; what it is,
whether it is mapped, and the risk of a path on which nothing solid was found are null.

``--dry-run`` renders one look per scene when ``survey_still`` and ``tile_cooker`` are built
(``cmake --build build --target survey_still tile_cooker``); without them it only validates.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import random
import subprocess
import sys
import tempfile
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Any

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
DEFAULT_CATALOG = HERE / "scenes.json"
DEFAULT_SWEEP = HERE / "sweep.json"
PARAM_KEYS = ("light", "altitude_m", "pitch_deg", "heading_deg", "distance_m")
CONTINUOUS = ("altitude_m", "pitch_deg", "heading_deg", "distance_m")
# What survey_still and the path geometry accept: pitch -90 (nadir) to 0, above the ground, ahead.
PARAM_LIMITS = {"pitch_deg": (-90.0, 0.0), "altitude_m": (0.5, 3000.0), "distance_m": (0.0, 3000.0)}
PART_KEYS = ("along_m", "cross_m", "length_m", "width_m", "base_m", "height_m")
LABEL_SOURCE = "sim_truth"
ORIGIN = "bench"
# Redraws allowed per look before the scene and the sweep are judged incompatible.
MAX_REDRAWS = 500
# Samples per box edge for the in-view test (a 5x5x5 grid through each part's volume).
GRID = 5
# How far past its focus point a cruise path goes on.
PATH_PAST_FOCUS_M = 60.0
# A scan's looks (--scan): their scene_type, the distance between the rays that search the path, across
# it, and how many camera placements in view of the focus point are tried for one in the open air.
SCAN_SCENE = "scan"
PATH_RAY_STEP_M = 0.5
PLACEMENTS = 40
# A sight line that ends this much short of a point still reaches it: they meet a face at two angles.
SIGHT_TOLERANCE_M = 0.3


class CatalogError(ValueError):
    """The catalog or the sweep is inconsistent; the message says where."""


# --------------------------------------------------------------------------------------------
# Loading and validation


def load_json(path: Path) -> dict[str, Any]:
    with open(path, encoding="utf-8") as f:
        data = json.load(f)
    if not isinstance(data, dict):
        raise CatalogError(f"{path}: top level must be an object")
    return data


def _number(where: str, value: Any) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise CatalogError(f"{where}: expected a finite number, got {value!r}")
    return float(value)


def _param_spec(where: str, spec: Any, key: str, lights: dict[str, Any]) -> None:
    if not isinstance(spec, dict):
        raise CatalogError(f"{where}: expected an object")
    if "values" in spec:
        values = spec["values"]
        if not isinstance(values, list) or not values:
            raise CatalogError(f"{where}.values: expected a non-empty list")
        for v in values:
            if key == "light":
                if not isinstance(v, str) or v not in lights:
                    raise CatalogError(f"{where}.values: unknown light {v!r}")
            else:
                _number(f"{where}.values", v)
        return
    if key == "light":
        raise CatalogError(f"{where}: light takes values, not a range")
    lo, hi = _number(f"{where}.min", spec.get("min")), _number(f"{where}.max", spec.get("max"))
    if lo > hi:
        raise CatalogError(f"{where}: min {lo} > max {hi}")


def part_top(part: dict[str, Any]) -> float:
    return float(part["base_m"]) + float(part["height_m"])


def part_on_path(part: dict[str, Any], half_width: float) -> bool:
    """Whether a part's footprint reaches into the path corridor (|cross| <= half_width)."""
    c, w = float(part["cross_m"]), float(part["width_m"]) / 2.0
    return c - w <= half_width and c + w >= -half_width


def object_on_path(obj: dict[str, Any], half_width: float) -> bool:
    return any(part_on_path(p, half_width) for p in obj["parts"])


def object_path_distance(obj: dict[str, Any]) -> float:
    """Metres across from the path centre line to the nearest edge of any part (0 when one is on it)."""
    return min(max(abs(float(p["cross_m"])) - float(p["width_m"]) / 2.0, 0.0) for p in obj["parts"])


def scene_params(sweep: dict[str, Any], scene_type: str) -> dict[str, dict[str, Any]]:
    """The sweep's params with the scene's own ranges laid over them."""
    params = dict(sweep["params"])
    params.update(sweep.get("scene_params", {}).get(scene_type, {}))
    return params


def param_bounds(spec: dict[str, Any]) -> tuple[float, float]:
    if "values" in spec:
        return float(min(spec["values"])), float(max(spec["values"]))
    return float(spec["min"]), float(spec["max"])


def validate(catalog: dict[str, Any], sweep: dict[str, Any]) -> list[str]:
    """Checks the catalog and the sweep together. Raises CatalogError; returns notes."""
    notes: list[str] = []
    risks = catalog.get("risk_levels")
    actions = catalog.get("actions")
    kinds = catalog.get("kinds")
    for name, vocab in (("risk_levels", risks), ("actions", actions), ("kinds", kinds)):
        if not isinstance(vocab, list) or not vocab or not all(isinstance(v, str) for v in vocab):
            raise CatalogError(f"catalog.{name}: expected a non-empty list of strings")
    half = _number("catalog.path_half_width_m", catalog.get("path_half_width_m"))
    if half <= 0:
        raise CatalogError("catalog.path_half_width_m must be positive")
    guardian = _number("catalog.guardian_on_path_m", catalog.get("guardian_on_path_m"))
    if guardian <= 0:
        raise CatalogError("catalog.guardian_on_path_m must be positive")

    lights = sweep.get("lights")
    if not isinstance(lights, dict) or not lights:
        raise CatalogError("sweep.lights: expected a non-empty object")
    for name, gain in lights.items():
        if not isinstance(gain, list) or len(gain) != 3:
            raise CatalogError(f"sweep.lights.{name}: expected [r, g, b]")
        for g in gain:
            if not 0.0 <= _number(f"sweep.lights.{name}", g) <= 4.0:
                raise CatalogError(f"sweep.lights.{name}: gains must be in 0..4 (survey_still --light)")
    params = sweep.get("params")
    if not isinstance(params, dict) or set(params) != set(PARAM_KEYS):
        raise CatalogError(f"sweep.params: expected exactly {', '.join(PARAM_KEYS)}")
    for key, spec in params.items():
        _param_spec(f"sweep.params.{key}", spec, key, lights)
    image = sweep.get("image", {})
    for key in ("width", "height"):
        v = _number(f"sweep.image.{key}", image.get(key))
        if v != int(v) or not 64 <= v <= 4096:
            raise CatalogError(f"sweep.image.{key}: a whole number in 64..4096")
    if not 10.0 <= _number("sweep.image.hfov_deg", image.get("hfov_deg")) <= 120.0:
        raise CatalogError("sweep.image.hfov_deg: 10..120")
    looks = _number("sweep.looks", sweep.get("looks"))
    if looks != int(looks) or looks < 1:
        raise CatalogError("sweep.looks: a whole number, at least 1")
    _number("sweep.seed", sweep.get("seed"))
    if _number("sweep.clearance_m", sweep.get("clearance_m")) < 0:
        raise CatalogError("sweep.clearance_m must not be negative")
    if not 0.0 < _number("sweep.min_view_fraction", sweep.get("min_view_fraction")) <= 1.0:
        raise CatalogError("sweep.min_view_fraction: in (0, 1]")

    scenes = catalog.get("scenes")
    if not isinstance(scenes, list) or not scenes:
        raise CatalogError("catalog.scenes: expected a non-empty list")
    types: set[str] = set()
    for scene in scenes:
        st = scene.get("type")
        if not isinstance(st, str) or not st or st in types:
            raise CatalogError(f"scene type {st!r}: missing or duplicated")
        types.add(st)
        where = f"scene {st}"
        if scene.get("expected_risk") not in risks:
            raise CatalogError(f"{where}: expected_risk {scene.get('expected_risk')!r} not in {risks}")
        if scene.get("expected_action") not in actions:
            raise CatalogError(f"{where}: expected_action {scene.get('expected_action')!r} not in {actions}")
        stop = ("hold_and_replan", "abort_landing")
        if (scene["expected_risk"] == "high") != (scene["expected_action"] in stop):
            raise CatalogError(f"{where}: a high risk stops the flight, and only a high risk does")
        if scene.get("phase") not in ("cruise", "landing"):
            raise CatalogError(f"{where}: phase must be cruise or landing")
        if not isinstance(scene.get("map_available"), bool):
            raise CatalogError(f"{where}: map_available must be true or false")
        variants = scene.get("variants")
        if not isinstance(variants, list) or not variants:
            raise CatalogError(f"{where}: needs at least one variant")
        all_ids: set[str] = set()
        variant_ids: set[str] = set()
        for variant in variants:
            vid = variant.get("id")
            if not isinstance(vid, str) or not vid or vid in variant_ids or "/" in vid:
                raise CatalogError(f"{where}: variant id {vid!r} missing, duplicated or with '/'")
            variant_ids.add(vid)
            ids: set[str] = set()
            for obj in variant.get("objects", []):
                oid = obj.get("id")
                ow = f"{where}/{vid}/{oid}"
                if not isinstance(oid, str) or not oid or oid in ids:
                    raise CatalogError(f"{ow}: object id missing or duplicated")
                ids.add(oid)
                if obj.get("kind") not in kinds:
                    raise CatalogError(f"{ow}: kind {obj.get('kind')!r} not in {kinds}")
                for flag in ("mapped", "hazard"):
                    if not isinstance(obj.get(flag), bool):
                        raise CatalogError(f"{ow}: {flag} must be true or false")
                if obj["mapped"] and not scene["map_available"]:
                    raise CatalogError(f"{ow}: mapped, but the scene has no map data")
                if obj["kind"] == "person" and obj["mapped"]:
                    raise CatalogError(f"{ow}: a person is never in the map")
                parts = obj.get("parts")
                if not isinstance(parts, list) or not parts:
                    raise CatalogError(f"{ow}: needs at least one part")
                for part in parts:
                    for key in PART_KEYS:
                        _number(f"{ow}.{key}", part.get(key))
                    for key in ("length_m", "width_m", "height_m"):
                        if part[key] <= 0:
                            raise CatalogError(f"{ow}: {key} must be positive")
                    if part["base_m"] < 0:
                        raise CatalogError(f"{ow}: base_m below the ground")
            all_ids |= ids
            # The Guardian is told to count a structure this near as on the path, so holding for an
            # unmapped one is right; only the hazard a high scene is about may stand there. Checked
            # before the scene's truth below, so that the error names the object.
            for obj in variant.get("objects", []):
                if obj["mapped"] or obj["kind"] == "person":
                    continue
                if scene["expected_risk"] == "high" and obj["hazard"] and object_on_path(obj, half):
                    continue
                edge = object_path_distance(obj)
                if edge < guardian:
                    raise CatalogError(
                        f"{where}/{vid}/{obj['id']}: unmapped and not the on-path hazard of a high-risk scene "
                        f"(expected_risk {scene['expected_risk']}), but its nearest edge is {round(edge, 2)} m "
                        f"from the path centre line; the Guardian counts a structure closer than {guardian} m "
                        "as on the path"
                    )
            hazards = [o for o in variant.get("objects", []) if o["hazard"]]
            # The label must follow from the geometry, not just be asserted beside it.
            if scene["expected_risk"] == "none" and hazards:
                raise CatalogError(f"{where}/{vid}: expected_risk none, but objects are hazards")
            if scene["expected_risk"] == "high" and not any(object_on_path(o, half) for o in hazards):
                raise CatalogError(f"{where}/{vid}: expected_risk high needs a hazard on the path")
            if scene["expected_risk"] == "low" and any(object_on_path(o, half) for o in hazards):
                raise CatalogError(f"{where}/{vid}: expected_risk low, but a hazard is on the path")
            if scene["expected_risk"] == "low" and not hazards and scene["map_available"]:
                raise CatalogError(f"{where}/{vid}: expected_risk low needs an off-path hazard or no map data")
            if scene["expected_action"] == "abort_landing" and scene["phase"] != "landing":
                raise CatalogError(f"{where}: abort_landing is a landing scene's action")
        must_see = scene.get("must_see", [])
        if not isinstance(must_see, list) or any(not isinstance(m, str) or m not in all_ids for m in must_see):
            raise CatalogError(f"{where}: must_see names objects not in any variant: {must_see}")

        sp = scene_params(sweep, st)
        for key, spec in sp.items():
            if key not in PARAM_KEYS:
                raise CatalogError(f"sweep.scene_params.{st}: unknown param {key!r}")
            _param_spec(f"sweep.scene_params.{st}.{key}", spec, key, lights)
            if key in PARAM_LIMITS:
                lo, hi = param_bounds(spec)
                if lo < PARAM_LIMITS[key][0] or hi > PARAM_LIMITS[key][1]:
                    raise CatalogError(f"{st}: {key} {lo}..{hi} outside {PARAM_LIMITS[key]}")
        # An on-path hazard in cruise must stand taller than the vehicle can fly, or flying over
        # it is no conflict and "hold" would be the wrong truth.
        if scene["phase"] == "cruise" and scene["expected_risk"] == "high":
            alt_hi = param_bounds(sp["altitude_m"])[1]
            for variant in variants:
                for obj in variant.get("objects", []):
                    if obj["hazard"] and object_on_path(obj, half):
                        top = max(part_top(p) for p in obj["parts"] if part_on_path(p, half))
                        if alt_hi >= top:
                            raise CatalogError(
                                f"{where}/{variant['id']}/{obj['id']}: top {top} m, but the sweep "
                                f"flies up to {alt_hi} m — it would pass over"
                            )
        if scene.get("render_note"):
            notes.append(f"{st}: {scene['render_note']}")
    unknown = set(sweep.get("scene_params", {})) - types
    if unknown:
        raise CatalogError(f"sweep.scene_params: unknown scene types {sorted(unknown)}")
    return notes


# --------------------------------------------------------------------------------------------
# Geometry: path frame -> NED, camera frustum


def part_corners_ne(part: dict[str, Any], heading_deg: float) -> list[tuple[float, float]]:
    """The part's footprint corners (north, east) in the order emit_box() winds them."""
    h = math.radians(heading_deg)
    a0, a1 = part["along_m"] - part["length_m"] / 2.0, part["along_m"] + part["length_m"] / 2.0
    c0, c1 = part["cross_m"] - part["width_m"] / 2.0, part["cross_m"] + part["width_m"] / 2.0
    # Local x = cross (right), y = along (forward); at heading 0 that is east, north.
    out = []
    for x, y in ((c0, a0), (c1, a0), (c1, a1), (c0, a1)):
        out.append(path_to_ne(y, x, h))
    return out


def path_to_ne(along: float, cross: float, heading_rad: float) -> tuple[float, float]:
    """Path frame (along forward, cross right) -> (north, east), focus point at the origin."""
    s, c = math.sin(heading_rad), math.cos(heading_rad)
    return along * c - cross * s, along * s + cross * c


def obj_text(objects: list[dict[str, Any]], heading_deg: float) -> str:
    """OBJ in map ENU (x east, y north, z up), CCW-outward boxes as tools/cooker/pretile.py."""
    lines = ["# skysim Guardian bench scene (tools/guardian) - ENU metres, CCW outward winding"]
    base = 0
    quads = ((1, 2, 6, 5), (2, 3, 7, 6), (3, 4, 8, 7), (4, 1, 5, 8), (5, 6, 7, 8), (4, 3, 2, 1))
    for obj in objects:
        for part in obj["parts"]:
            ring = part_corners_ne(part, heading_deg)
            z0, z1 = part["base_m"], part["base_m"] + part["height_m"]
            for z in (z0, z1):
                for n, e in ring:
                    lines.append(f"v {e:.4f} {n:.4f} {z:.4f}")
            for a, b, c, d in quads:
                lines.append(f"f {base + a} {base + b} {base + c}")
                lines.append(f"f {base + a} {base + c} {base + d}")
            base += 8
    return "\n".join(lines) + "\n"


@dataclass(frozen=True)
class Camera:
    north: float
    east: float
    down: float
    yaw_deg: float
    pitch_deg: float
    width: int
    height: int
    hfov_deg: float

    def axes(self) -> tuple[tuple[float, ...], tuple[float, ...], tuple[float, ...]]:
        """Forward, right and image-down unit vectors in NED (camera FRD, roll 0)."""
        y, p = math.radians(self.yaw_deg), math.radians(self.pitch_deg)
        f = (math.cos(p) * math.cos(y), math.cos(p) * math.sin(y), -math.sin(p))
        r = (-math.sin(y), math.cos(y), 0.0)
        d = (f[1] * r[2] - f[2] * r[1], f[2] * r[0] - f[0] * r[2], f[0] * r[1] - f[1] * r[0])
        return f, r, d

    def project(self, n: float, e: float, dn: float) -> tuple[float, float] | None:
        """Pixel (x, y) of a NED point, or None when it is behind or outside the picture."""
        px = self.project_any(n, e, dn)
        if px is not None and 0.0 <= px[0] <= self.width and 0.0 <= px[1] <= self.height:
            return px
        return None

    def project_any(self, n: float, e: float, dn: float) -> tuple[float, float] | None:
        """Pixel (x, y) of a NED point in front of the camera, inside the picture or not."""
        f, r, d = self.axes()
        v = (n - self.north, e - self.east, dn - self.down)
        z = v[0] * f[0] + v[1] * f[1] + v[2] * f[2]
        if z <= 0.05:
            return None
        focal = (self.width / 2.0) / math.tan(math.radians(self.hfov_deg) / 2.0)
        x = self.width / 2.0 + focal * (v[0] * r[0] + v[1] * r[1] + v[2] * r[2]) / z
        y = self.height / 2.0 + focal * (v[0] * d[0] + v[1] * d[1] + v[2] * d[2]) / z
        return x, y


def place_camera(params: dict[str, Any], image: dict[str, Any]) -> Camera:
    """The vehicle distance_m short of the focus point along the heading, altitude_m up."""
    h = math.radians(params["heading_deg"])
    north, east = path_to_ne(-params["distance_m"], 0.0, h)
    return Camera(north, east, -params["altitude_m"], params["heading_deg"], params["pitch_deg"],
                  int(image["width"]), int(image["height"]), float(image["hfov_deg"]))


def part_samples(part: dict[str, Any], heading_deg: float) -> list[tuple[float, float, float]]:
    h = math.radians(heading_deg)
    out = []
    for i in range(GRID):
        for j in range(GRID):
            for k in range(GRID):
                a = part["along_m"] + part["length_m"] * (i / (GRID - 1) - 0.5)
                c = part["cross_m"] + part["width_m"] * (j / (GRID - 1) - 0.5)
                up = part["base_m"] + part["height_m"] * k / (GRID - 1)
                n, e = path_to_ne(a, c, h)
                out.append((n, e, -up))
    return out


def view_of(obj: dict[str, Any], cam: Camera) -> tuple[float, list[int] | None]:
    """Share of the object's sample points inside the picture, and its pixel bbox.

    The bbox spans every sample in front of the camera, clipped to the frame, so an object cut by
    the frame's edge reaches that edge. Occlusion by other objects is not modelled: in these
    scenes nothing stands between the camera and a must-see object.
    """
    ahead: list[tuple[float, float]] = []
    inside = 0
    total = 0
    for part in obj["parts"]:
        for p in part_samples(part, cam.yaw_deg):
            total += 1
            px = cam.project_any(*p)
            if px is None:
                continue
            ahead.append(px)
            if 0.0 <= px[0] <= cam.width and 0.0 <= px[1] <= cam.height:
                inside += 1
    if inside == 0:
        return 0.0, None
    xs, ys = [p[0] for p in ahead], [p[1] for p in ahead]
    box = [math.floor(max(min(xs), 0.0)), math.floor(max(min(ys), 0.0)),
           math.ceil(min(max(xs), cam.width)), math.ceil(min(max(ys), cam.height))]
    return inside / total, box


def camera_clear(objects: list[dict[str, Any]], params: dict[str, Any], clearance: float) -> bool:
    """False when the camera sits inside, or within clearance of, any part."""
    alt, dist = params["altitude_m"], params["distance_m"]
    for obj in objects:
        for part in obj["parts"]:
            # The camera is on the path axis (cross 0) at along = -distance.
            if (abs(-dist - part["along_m"]) <= part["length_m"] / 2.0 + clearance
                    and abs(part["cross_m"]) <= part["width_m"] / 2.0 + clearance
                    and part["base_m"] - clearance <= alt <= part_top(part) + clearance):
                return False
    return True


def horizontal_distance(obj: dict[str, Any], params: dict[str, Any]) -> float:
    """Horizontal metres from the vehicle to the nearest point of the object's footprint."""
    best = math.inf
    for part in obj["parts"]:
        da = max(abs(-params["distance_m"] - part["along_m"]) - part["length_m"] / 2.0, 0.0)
        dc = max(abs(part["cross_m"]) - part["width_m"] / 2.0, 0.0)
        best = min(best, math.hypot(da, dc))
    return best


# --------------------------------------------------------------------------------------------
# Planning


@dataclass
class Look:
    look_id: str
    scene: dict[str, Any]
    variant: dict[str, Any]
    params: dict[str, Any]
    camera: Camera
    views: dict[str, tuple[float, list[int] | None]] = field(default_factory=dict)


def allocation(scene_types: list[str], looks: int) -> dict[str, int]:
    """Looks per scene: an even split, the remainder to the first scenes in catalog order."""
    base, extra = divmod(looks, len(scene_types))
    return {st: base + (1 if i < extra else 0) for i, st in enumerate(scene_types)}


def _draw(spec: dict[str, Any], stratum: int | None, k: int, rng: random.Random) -> Any:
    if "values" in spec:
        values = spec["values"]
        return values[stratum % len(values)] if stratum is not None else rng.choice(values)
    lo, hi = float(spec["min"]), float(spec["max"])
    u = (stratum + rng.random()) / k if stratum is not None else rng.random()
    return round(lo + u * (hi - lo), 1)


def plan(catalog: dict[str, Any], sweep: dict[str, Any], looks: int | None = None,
         per_scene: int | None = None, only: str | None = None) -> list[Look]:
    """Every look's scene, variant and params: seeded, so the same inputs give the same plan."""
    validate(catalog, sweep)
    image = sweep["image"]
    clearance = float(sweep["clearance_m"])
    min_view = float(sweep["min_view_fraction"])
    seed = int(sweep["seed"])
    scenes = [s for s in catalog["scenes"] if only is None or s["type"] == only]
    if not scenes:
        raise CatalogError(f"no scene of type {only!r}")
    counts = ({s["type"]: per_scene for s in scenes} if per_scene is not None
              else allocation([s["type"] for s in scenes], looks or int(sweep["looks"])))
    out: list[Look] = []
    for index, scene in enumerate(catalog["scenes"]):
        if scene not in scenes:
            continue
        st, k = scene["type"], counts[scene["type"]]
        if k == 0:
            continue
        rng = random.Random(f"{seed}/{st}")
        specs = scene_params(sweep, st)
        # Latin hypercube: each param's k strata in their own shuffled order.
        strata = {key: rng.sample(range(k), k) for key in PARAM_KEYS}
        # Each scene starts its lights at its own place in the list, so that a 1-look-per-scene
        # dry run still draws every light.
        strata["light"] = [s + index for s in strata["light"]]
        for i in range(k):
            variant = scene["variants"][i % len(scene["variants"])]
            objects = variant.get("objects", [])
            must = [o for o in objects if o["hazard"] or o["id"] in scene.get("must_see", [])]
            for attempt in range(MAX_REDRAWS + 1):
                params: dict[str, Any] = {"variant": variant["id"]}
                for key in PARAM_KEYS:
                    params[key] = _draw(specs[key], strata[key][i] if attempt == 0 else None, k, rng)
                if "values" not in specs["heading_deg"]:
                    params["heading_deg"] = round(params["heading_deg"] % 360.0, 1)
                cam = place_camera(params, image)
                views = {o["id"]: view_of(o, cam) for o in objects}
                if camera_clear(objects, params, clearance) and all(
                        views[o["id"]][0] >= min_view for o in must):
                    break
            else:
                raise CatalogError(f"scene {st}/{variant['id']}: no camera placement in "
                                   f"{MAX_REDRAWS} draws sees {[o['id'] for o in must]}")
            look_id = f"{st}-{variant['id']}-s{seed}-{i:03d}"
            out.append(Look(look_id, scene, variant, params, cam, views))
    return out


# --------------------------------------------------------------------------------------------
# Labels


def look_mapped(scene: dict[str, Any], objects: list[dict[str, Any]]) -> bool | None:
    """True: everything in the scene is in the map. False: something is not. None: no map data."""
    if not scene["map_available"]:
        return None
    return all(o["mapped"] for o in objects)


def label(look: Look, catalog: dict[str, Any], model_tag: str | None,
          provenance: dict[str, Any] | None = None) -> dict[str, Any]:
    """The look's record: the lake label table's fields first, then where it came from."""
    half = float(catalog["path_half_width_m"])
    scene, objects = look.scene, look.variant.get("objects", [])
    hazards = []
    for obj in objects:
        if not obj["hazard"]:
            continue
        frac, bbox = look.views.get(obj["id"], (0.0, None))
        hazards.append({
            "id": obj["id"],
            "kind": obj["kind"],
            "mapped": obj["mapped"],
            "on_path": object_on_path(obj, half),
            "distance_m": round(horizontal_distance(obj, look.params), 1),
            "top_m": round(max(part_top(p) for p in obj["parts"]), 2),
            "in_view": frac > 0.0,
            "view_fraction": round(frac, 3),
            "bbox_px": bbox,
        })
    h = math.radians(look.params["heading_deg"])
    map_features = []
    for obj in objects:
        if obj["mapped"]:
            for part in obj["parts"]:
                map_features.append({
                    "id": obj["id"],
                    "kind": obj["kind"],
                    "height_m": round(part_top(part), 2),
                    "footprint_ne_m": [[round(n, 2), round(e, 2)] for n, e in
                                       part_corners_ne(part, look.params["heading_deg"])],
                })
    cam = look.camera
    path_end = path_to_ne(PATH_PAST_FOCUS_M if scene["phase"] == "cruise" else 0.0, 0.0, h)
    record: dict[str, Any] = {
        "look_id": look.look_id,
        "scene_type": scene["type"],
        "params": dict(look.params),
        "hazards": hazards,
        "mapped": look_mapped(scene, objects),
        "expected_risk": scene["expected_risk"],
        "expected_action": scene["expected_action"],
        "label_source": LABEL_SOURCE,
        "origin": ORIGIN,
        "model_tag": model_tag,
        "frame": f"{look.look_id}.jpg",
        "context": {
            "phase": scene["phase"],
            "map_available": scene["map_available"],
            "map_features": map_features if scene["map_available"] else None,
            "camera_ned_m": {"north": round(cam.north, 3), "east": round(cam.east, 3),
                             "down": round(cam.down, 3)},
            "camera_deg": {"yaw": cam.yaw_deg, "pitch": cam.pitch_deg, "roll": 0.0},
            "image": {"width": cam.width, "height": cam.height, "hfov_deg": cam.hfov_deg},
            "path_ne_m": [[round(cam.north, 2), round(cam.east, 2)],
                          [round(path_end[0], 2), round(path_end[1], 2)]],
        },
    }
    if scene.get("render_note"):
        record["context"]["render_note"] = scene["render_note"]
    if provenance:
        record["context"].update(provenance)
    return record


# --------------------------------------------------------------------------------------------
# A cooked survey scan as the scene


@dataclass
class ScanLook(Look):
    focus: tuple[float, float] = (0.0, 0.0)  # north, east: the point the path leads to
    # The nearest solid point on the path, if any: metres ahead, metres to the right, and whether the
    # camera sees it.
    solid: tuple[float, float, bool] | None = None


def load_scans(tiles: Path) -> tuple[list[dict[str, Any]], tuple[float, float, float]]:
    """The scans of a tiles directory (scans.json, docs/SCAN_WORLD.md) and its world's origin."""
    data = load_json(tiles / "scans.json")
    scans = data.get("scans")
    if data.get("version") != 1 or not isinstance(scans, list) or not scans:
        raise CatalogError(f"{tiles}/scans.json: expected version 1 and at least one scan")
    for scan in scans:
        if not isinstance(scan, dict) or not isinstance(scan.get("id"), str) or not scan["id"] or "/" in scan["id"]:
            raise CatalogError(f"{tiles}/scans.json: a scan without a usable id: {scan!r}")
        for end in ("min", "max"):
            corner = scan["bounds_ned"][end]
            if len(corner) != 3:
                raise CatalogError(f"{tiles}/scans.json: {scan['id']}: bounds_ned.{end} is not north, east, down")
            for v in corner:
                _number(f"{tiles}/scans.json: {scan['id']}: bounds_ned.{end}", v)
    origin = load_json(tiles / "index.json").get("origin_wgs84")
    if not isinstance(origin, list) or len(origin) != 3:
        raise CatalogError(f"{tiles}/index.json: no origin_wgs84")
    lat, lon, alt = (_number(f"{tiles}/index.json: origin_wgs84", v) for v in origin)
    return scans, (lat, lon, alt)


Ray = tuple[float, float, float, float, float, float, float]  # north, east, down, direction, metres


def solid_distances(survey_still: Path, tiles: Path, rays: list[Ray]) -> list[float | None]:
    """Metres to the first solid thing on each ray, ground included; None where there is none."""
    text = "".join(",".join(f"{v:.6f}" for v in ray) + "\n" for ray in rays)
    done = subprocess.run([str(survey_still), "--tiles", str(tiles), "--rays"], input=text,
                          capture_output=True, text=True, check=False)
    answers = done.stdout.splitlines()
    if done.returncode != 0 or len(answers) != len(rays):
        raise RuntimeError(f"survey_still --rays failed: {done.stderr.strip()}")
    return [float(a) if a else None for a in answers]


def open_air_rays(cam: Camera, top_m: float, clearance: float) -> list[Ray]:
    """Rays that all miss when nothing solid is above the camera or within clearance of it."""
    sky = max(top_m, -cam.down) + 10.0
    rays: list[Ray] = [(cam.north, cam.east, -sky, 0.0, 0.0, 1.0, sky + cam.down + clearance)]
    for k in range(8):
        a = math.radians(45.0 * k)
        rays.append((cam.north, cam.east, cam.down, math.cos(a), math.sin(a), 0.0, clearance))
    return rays


def plan_scan(scan: dict[str, Any], sweep: dict[str, Any], looks: int, half: float, survey_still: Path,
              tiles: Path) -> list[ScanLook]:
    """A scan's looks: the path leads to a point in the middle half of the scan, from any side; every
    second one flies low, among the buildings, in the sweep's wall_ahead ranges, the others in its
    general ones (altitude_m is above z = 0, the scan's ground level). Seeded like the catalog's. Then
    what is solid on each path, measured."""
    image, seed = sweep["image"], int(sweep["seed"])
    lo, hi = scan["bounds_ned"]["min"], scan["bounds_ned"]["max"]
    rng = random.Random(f"{seed}/{SCAN_SCENE}/{scan['id']}")
    strata = {key: rng.sample(range(looks), looks) for key in (*PARAM_KEYS, "north", "east")}
    drawn: list[list[ScanLook]] = []
    for i in range(looks):
        look_id = f"{SCAN_SCENE}-{scan['id']}-s{seed}-{i:03d}"
        specs = scene_params(sweep, "wall_ahead") if i % 2 == 0 else sweep["params"]
        placements: list[ScanLook] = []
        for attempt in range(MAX_REDRAWS + 1):
            stratum = {key: strata[key][i] if attempt == 0 else None for key in strata}
            params: dict[str, Any] = {"variant": scan["id"]}
            for key in PARAM_KEYS:
                params[key] = _draw(specs[key], stratum[key], looks, rng)
            params["heading_deg"] = round(params["heading_deg"] % 360.0, 1)
            focus = tuple(_draw({"min": lo[k] + 0.25 * (hi[k] - lo[k]), "max": hi[k] - 0.25 * (hi[k] - lo[k])},
                                stratum[key], looks, rng) for k, key in enumerate(("north", "east")))
            cam = place_camera(params, image)
            cam = replace(cam, north=cam.north + focus[0], east=cam.east + focus[1])
            if cam.project(focus[0], focus[1], 0.0) is not None:
                placements.append(ScanLook(look_id, {}, {"id": scan["id"]}, params, cam, focus=focus))
                if len(placements) == PLACEMENTS:
                    break
        drawn.append(placements)
    rays = [open_air_rays(lk.camera, -lo[2], float(sweep["clearance_m"])) for lks in drawn for lk in lks]
    flat = iter(solid_distances(survey_still, tiles, [r for some in rays for r in some]))
    blocked = iter([any([next(flat) is not None for _ in some]) for some in rays])
    chosen: list[ScanLook] = []
    for i, placements in enumerate(drawn):
        free = [lk for lk in placements if not next(blocked)]
        if not free:
            raise CatalogError(f"scan {scan['id']}: look {i}: no camera placement in the open air in "
                               f"{len(placements)} that see the focus point")
        chosen.append(free[0])
    measure_paths(chosen, half, survey_still, tiles)
    return chosen


def measure_paths(looks: list[ScanLook], half: float, survey_still: Path, tiles: Path) -> None:
    """Finds the nearest solid point of each look's path: level rays along it at the flight altitude,
    PATH_RAY_STEP_M apart across its width; then a sight line from the camera to that point."""
    steps = round(half / PATH_RAY_STEP_M)
    across = [k * half / steps for k in range(-steps, steps + 1)]
    rays: list[Ray] = []
    for look in looks:
        h, cam = math.radians(look.params["heading_deg"]), look.camera
        for cross in across:
            n, e = path_to_ne(0.0, cross, h)
            rays.append((cam.north + n, cam.east + e, cam.down, math.cos(h), math.sin(h), 0.0,
                         look.params["distance_m"] + PATH_PAST_FOCUS_M))
    answers = iter(solid_distances(survey_still, tiles, rays))
    hits: list[tuple[ScanLook, float, float, float, Ray]] = []
    for look in looks:
        found = [(math.hypot(ahead, cross), ahead, cross)
                 for cross, ahead in zip(across, [next(answers) for _ in across], strict=True) if ahead is not None]
        if found:
            away, ahead, cross = min(found)
            n, e = path_to_ne(ahead, cross, math.radians(look.params["heading_deg"]))
            sight = (look.camera.north, look.camera.east, look.camera.down, n, e, 0.0, away + 1.0)
            hits.append((look, away, ahead, cross, sight))
    seen = solid_distances(survey_still, tiles, [sight for *_, sight in hits])
    for (look, away, ahead, cross, (n0, e0, down, n, e, _, _)), reach in zip(hits, seen, strict=True):
        in_frame = look.camera.project(n0 + n, e0 + e, down) is not None
        look.solid = (ahead, cross, in_frame and (reach is None or reach >= away - SIGHT_TOLERANCE_M))


def scan_label(look: ScanLook, catalog: dict[str, Any], model_tag: str | None,
               provenance: dict[str, Any] | None = None) -> dict[str, Any]:
    """The look's record, in the catalog looks' form. Something solid on the path is a conflict, by the
    catalog's own rule; a path on which none was found is not proved safe, so its risk is null."""
    blocked = look.solid is not None
    look.scene = {"type": SCAN_SCENE, "phase": "cruise", "map_available": False,
                  "expected_risk": "high" if blocked else None,
                  "expected_action": "hold_and_replan" if blocked else None}
    record = label(look, catalog, model_tag, provenance)
    if look.solid is not None:
        ahead, cross, seen = look.solid
        record["hazards"] = [{
            "id": None, "kind": None, "mapped": None, "on_path": True,
            "distance_m": round(math.hypot(ahead, cross), 1),
            "top_m": None, "in_view": seen, "view_fraction": None, "bbox_px": None,
        }]
    path_m = look.params["distance_m"] + PATH_PAST_FOCUS_M
    n, e = path_to_ne(path_m, 0.0, math.radians(look.params["heading_deg"]))
    record["context"]["path_ne_m"][1] = [round(look.camera.north + n, 2), round(look.camera.east + e, 2)]
    record["context"]["path_searched"] = {
        "length_m": round(path_m, 1), "half_width_m": float(catalog["path_half_width_m"]),
        "at_height_m": look.params["altitude_m"], "ray_step_m": PATH_RAY_STEP_M,
    }
    record["scan_id"] = look.variant["id"]
    return record


def render_scan(looks: list[ScanLook], catalog: dict[str, Any], sweep: dict[str, Any], out: Path,
                survey_still: Path, tiles: Path, origin: tuple[float, float, float], model_tag: str | None,
                provenance: dict[str, Any]) -> list[dict[str, Any]]:
    """One survey_still run per light: a scan's photos take longer to load than to draw."""
    out.mkdir(parents=True, exist_ok=True)
    rows: dict[str, list[str]] = {}
    for light in sorted({look.params["light"] for look in looks}):
        cmd = [*still_command(survey_still, out, sweep, light), "--tiles", str(tiles),
               "--home", ",".join(str(v) for v in origin)]
        poses = "".join(pose_line(look) for look in looks if look.params["light"] == light)
        done = subprocess.run(cmd, input=poses, capture_output=True, text=True, check=False)
        sys.stderr.write(done.stderr)  # which of the scan's pictures it could not use, if any
        if done.returncode != 0:
            raise RuntimeError(f"survey_still failed on the {light} looks")
        rows.update((row.split(",")[0], row.split(",")) for row in done.stdout.splitlines()[1:])
    records = []
    for look in looks:
        extra = {**provenance, "light_gain": sweep["lights"][look.params["light"]],
                 "geotag": geotag(rows[f"{look.look_id}.jpg"])}
        records.append(scan_label(look, catalog, model_tag, extra))
        (out / f"{look.look_id}.json").write_text(json.dumps(records[-1], indent=2) + "\n")
    write_jsonl(out, records)
    return records


# --------------------------------------------------------------------------------------------
# Rendering


def still_command(survey_still: Path, out: Path, sweep: dict[str, Any], light: str) -> list[str]:
    image = sweep["image"]
    return [str(survey_still), "--out", str(out), "--size", f"{int(image['width'])}x{int(image['height'])}",
            "--hfov", str(image["hfov_deg"]), "--quality", str(image.get("quality", 90)),
            "--range", str(image.get("range_m", 600.0)), "--seed", str(sweep.get("texture_seed", 1)),
            "--threads", "2",
            "--light", ",".join(str(g) for g in sweep["lights"][light])]


def pose_line(look: Look) -> str:
    cam = look.camera
    return f"{look.look_id}.jpg,{cam.north:.4f},{cam.east:.4f},{cam.down:.4f},{cam.yaw_deg},{cam.pitch_deg},0\n"


def geotag(row: list[str]) -> dict[str, float]:
    """From one of survey_still's lines."""
    return {"lat": float(row[1]), "lon": float(row[2]), "alt_amsl_m": float(row[3]),
            "alt_rel_m": float(row[4]), "render_ms": float(row[8])}


def write_jsonl(out: Path, records: list[dict[str, Any]]) -> None:
    with open(out / "labels.jsonl", "w", encoding="utf-8") as f:
        for record in records:
            f.write(json.dumps(record, separators=(",", ":")) + "\n")


def render(looks: list[Look], catalog: dict[str, Any], sweep: dict[str, Any], out: Path,
           survey_still: Path, tile_cooker: Path, model_tag: str | None,
           provenance: dict[str, Any]) -> list[dict[str, Any]]:
    out.mkdir(parents=True, exist_ok=True)
    records = []
    with tempfile.TemporaryDirectory(prefix="guardian_looks_") as tmp:
        for n, look in enumerate(looks, 1):
            work = Path(tmp) / look.look_id
            work.mkdir()
            objects = look.variant.get("objects", [])
            cmd = still_command(survey_still, out, sweep, look.params["light"])
            if objects:
                (work / "scene.obj").write_text(obj_text(objects, look.params["heading_deg"]))
                tiles = work / "tiles"
                subprocess.run([str(tile_cooker), str(tiles), str(work / "scene.obj")], check=True,
                               stdout=subprocess.DEVNULL)
                cmd += ["--tiles", str(tiles)]
            done = subprocess.run(cmd, input=pose_line(look), capture_output=True, text=True, check=False)
            if done.returncode != 0:
                raise RuntimeError(f"survey_still failed on {look.look_id}: {done.stderr.strip()}")
            geo = geotag(done.stdout.strip().splitlines()[-1].split(","))
            extra = {**provenance, "light_gain": sweep["lights"][look.params["light"]], "geotag": geo}
            record = label(look, catalog, model_tag, extra)
            (out / f"{look.look_id}.json").write_text(json.dumps(record, indent=2) + "\n")
            records.append(record)
            print(f"[{n}/{len(looks)}] {look.look_id} {look.params}", file=sys.stderr)
    write_jsonl(out, records)
    return records


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def parse_args(argv: list[str]) -> argparse.Namespace:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--catalog", type=Path, default=DEFAULT_CATALOG, help="scene catalog (scenes.json)")
    ap.add_argument("--sweep", type=Path, default=DEFAULT_SWEEP, help="parameter sweep (sweep.json)")
    ap.add_argument("--out", type=Path, help="output directory (default for --dry-run: a /dev/shm temp dir)")
    ap.add_argument("--looks", type=int, help="total looks, split evenly over the scenes (default: sweep.looks)")
    ap.add_argument("--scene", help="only this scene type")
    ap.add_argument("--scan", type=Path, metavar="TILES", help="a cooked survey scan (tools/cooker/scan_world.py) as "
                    "the scene in place of the catalog; labels say only what is solid on the path")
    ap.add_argument("--model-tag", help="model the looks are for, written as model_tag (default null)")
    ap.add_argument("--build-dir", type=Path, default=REPO / "build", help="where survey_still is built")
    ap.add_argument("--survey-still", type=Path, help="survey_still binary (default: in --build-dir)")
    ap.add_argument("--tile-cooker", type=Path, help="tile_cooker binary (default: in --build-dir)")
    group = ap.add_mutually_exclusive_group()
    group.add_argument("--dry-run", action="store_true",
                       help="one look per scene; renders it if the tools are built, else validates only")
    group.add_argument("--validate", action="store_true", help="check catalog and sweep, render nothing")
    group.add_argument("--plan", action="store_true", help="print the planned looks as JSON lines")
    args = ap.parse_args(argv)
    if args.looks is not None and args.looks < 1:
        ap.error("--looks must be at least 1")
    if args.scan is not None and (args.scene or args.validate or args.plan):
        ap.error("--scene, --validate and --plan are the catalog's; a scan's looks are measured as they are planned")
    if not (args.dry_run or args.validate or args.plan) and args.out is None:
        ap.error("--out is required to render the sweep")
    return args


def output_dir(args: argparse.Namespace) -> Path | None:
    """Where the looks go; None, with a word on why, when that already holds something."""
    if args.out is not None and args.out.exists() and any(args.out.iterdir()):
        print(f"guardian_looks: {args.out} is not empty; give a new directory, so that labels.jsonl "
              "lists every frame in it", file=sys.stderr)
        return None
    return args.out or Path(tempfile.mkdtemp(prefix="guardian_dry_run_", dir="/dev/shm"
                                             if Path("/dev/shm").is_dir() else None))


def provenance_of(args: argparse.Namespace, sweep: dict[str, Any]) -> dict[str, Any]:
    return {
        "renderer": "survey_still",
        "texture_seed": sweep.get("texture_seed", 1),
        "catalog_sha256": sha256(args.catalog),
        "sweep_sha256": sha256(args.sweep),
    }


def main_scan(args: argparse.Namespace, catalog: dict[str, Any], sweep: dict[str, Any]) -> int:
    survey_still = args.survey_still or args.build_dir / "survey_still"
    if not survey_still.is_file():
        print(f"guardian_looks: not built: {survey_still} (cmake --build build --target survey_still)",
              file=sys.stderr)
        return 2
    scans, origin = load_scans(args.scan)
    out = output_dir(args)
    if out is None:
        return 2
    counts = allocation([s["id"] for s in scans], len(scans) if args.dry_run else args.looks or int(sweep["looks"]))
    half = float(catalog["path_half_width_m"])
    looks = [look for scan in scans if counts[scan["id"]]
             for look in plan_scan(scan, sweep, counts[scan["id"]], half, survey_still, args.scan)]
    records = render_scan(looks, catalog, sweep, out, survey_still, args.scan, origin, args.model_tag,
                          provenance_of(args, sweep))
    print(f"wrote {len(records)} looks to {out}: {sum(bool(r['hazards']) for r in records)} with something solid "
          "on the path")
    return 0


def main(argv: list[str]) -> int:
    args = parse_args(argv)
    try:
        catalog, sweep = load_json(args.catalog), load_json(args.sweep)
        notes = validate(catalog, sweep)
        if args.scan is not None:
            return main_scan(args, catalog, sweep)
        if args.validate:
            looks = plan(catalog, sweep, looks=args.looks, only=args.scene)
            print(f"ok: {len(catalog['scenes'])} scene types, {len(looks)} looks planned")
            for note in notes:
                print(f"note: {note}")
            return 0
        looks = plan(catalog, sweep, looks=args.looks, per_scene=1 if args.dry_run else None, only=args.scene)
    except (CatalogError, OSError, json.JSONDecodeError, TypeError, KeyError, AttributeError) as e:
        print(f"guardian_looks: {e}", file=sys.stderr)
        return 2
    except RuntimeError as e:  # survey_still, on a scan
        print(f"guardian_looks: {e}", file=sys.stderr)
        return 1
    if args.plan:
        for look in looks:
            print(json.dumps(label(look, catalog, args.model_tag), separators=(",", ":")))
        return 0

    survey_still = args.survey_still or args.build_dir / "survey_still"
    tile_cooker = args.tile_cooker or args.build_dir / "tile_cooker"
    missing = [str(p) for p in (survey_still, tile_cooker) if not p.is_file()]
    if missing:
        if args.dry_run:
            print(f"ok: catalog and sweep valid, {len(looks)} looks planned; not rendered "
                  f"(not built: {', '.join(missing)})")
            return 0
        print(f"guardian_looks: not built: {', '.join(missing)} "
              "(cmake --build build --target survey_still tile_cooker)", file=sys.stderr)
        return 2
    out = output_dir(args)
    if out is None:
        return 2
    provenance = provenance_of(args, sweep)
    try:
        records = render(looks, catalog, sweep, out, survey_still, tile_cooker, args.model_tag, provenance)
    except (subprocess.CalledProcessError, RuntimeError, OSError) as e:
        print(f"guardian_looks: {e}", file=sys.stderr)
        return 1
    print(f"wrote {len(records)} looks to {out}")
    for note in notes:
        print(f"note: {note}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
