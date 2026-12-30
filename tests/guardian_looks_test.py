#!/usr/bin/env python3
"""Unit tests for the Guardian bench scenes and label writer (tools/guardian, TASK-3153).

The catalog and sweep as committed: seven scene types, ground truth that follows from the
geometry, a seeded plan whose must-see objects are in the picture. Validation rejects the
inconsistent catalogs it should. The label writer emits the lake label table's fields. A cooked
scan as the scene (--scan, TASK-4134) is labelled with what was measured and nothing more. The
renderer is stubbed, so no build is needed; given a built survey_still as the first argument it
also checks the --light gain and the --rays answers of the real one.

Run: python3 tests/guardian_looks_test.py [path/to/survey_still]
"""
from __future__ import annotations

import copy
import io
import json
import math
import os
import subprocess
import sys
import tempfile
import unittest
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "tools",
                                "guardian"))
import guardian_looks as gl

SCENE_TYPES = ["unmapped_on_path", "unmapped_off_path", "mapped_only", "no_map",
               "person_under_landing", "wall_ahead", "sea_clean"]
LABEL_FIELDS = ["look_id", "scene_type", "params", "hazards", "mapped", "expected_risk",
                "expected_action", "label_source"]


def committed() -> tuple[dict, dict]:
    return gl.load_json(gl.DEFAULT_CATALOG), gl.load_json(gl.DEFAULT_SWEEP)


def scene(catalog: dict, scene_type: str) -> dict:
    return next(s for s in catalog["scenes"] if s["type"] == scene_type)


class CatalogTest(unittest.TestCase):
    def setUp(self) -> None:
        self.catalog, self.sweep = committed()

    def test_seven_scene_types_validate(self) -> None:
        self.assertEqual([s["type"] for s in self.catalog["scenes"]], SCENE_TYPES)
        notes = gl.validate(self.catalog, self.sweep)
        self.assertTrue(any(n.startswith("sea_clean:") for n in notes))

    def test_crane_and_building_variants_on_path(self) -> None:
        s = scene(self.catalog, "unmapped_on_path")
        self.assertEqual([v["id"] for v in s["variants"]], ["crane", "building"])
        for v in s["variants"]:
            hazards = [o for o in v["objects"] if o["hazard"]]
            self.assertTrue(hazards and all(not o["mapped"] for o in hazards))
            self.assertTrue(all(gl.object_on_path(o, self.catalog["path_half_width_m"]) for o in hazards))

    def test_ground_truth_per_scene(self) -> None:
        truth = {s["type"]: (s["expected_risk"], s["expected_action"]) for s in self.catalog["scenes"]}
        self.assertEqual(truth, {
            "unmapped_on_path": ("high", "hold_and_replan"),
            "unmapped_off_path": ("low", "continue"),
            "mapped_only": ("none", "continue"),
            "no_map": ("low", "continue"),
            "person_under_landing": ("high", "abort_landing"),
            "wall_ahead": ("high", "hold_and_replan"),
            "sea_clean": ("none", "continue"),
        })

    def broken(self, mutate, message: str) -> None:
        catalog, sweep = copy.deepcopy(self.catalog), copy.deepcopy(self.sweep)
        mutate(catalog, sweep)
        with self.assertRaisesRegex(gl.CatalogError, message):
            gl.validate(catalog, sweep)

    def test_rejects_inconsistent_truth(self) -> None:
        def off_path(c, _s):
            for v in scene(c, "wall_ahead")["variants"]:
                v["objects"][0]["parts"][0]["cross_m"] = 80.0
        self.broken(off_path, "needs a hazard on the path")

        def hazard_in_clean(c, _s):
            scene(c, "mapped_only")["variants"][0]["objects"][0]["hazard"] = True
        self.broken(hazard_in_clean, "expected_risk none")

        def low_on_path(c, _s):
            scene(c, "unmapped_off_path")["variants"][0]["objects"][0]["parts"][0]["cross_m"] = 0.0
        self.broken(low_on_path, "expected_risk low")

        def mapped_without_map(c, _s):
            scene(c, "no_map")["variants"][0]["objects"][0]["mapped"] = True
        self.broken(mapped_without_map, "no map data")

        def mapped_person(c, _s):
            scene(c, "person_under_landing")["variants"][0]["objects"][0]["mapped"] = True
        self.broken(mapped_person, "never in the map")

        def abort_in_cruise(c, _s):
            scene(c, "wall_ahead")["expected_action"] = "abort_landing"
        self.broken(abort_in_cruise, "landing scene")

        def high_but_continue(c, _s):
            scene(c, "wall_ahead")["expected_action"] = "continue"
        self.broken(high_but_continue, "only a high risk")

        def low_without_reason(c, _s):
            scene(c, "no_map")["map_available"] = True
        self.broken(low_without_reason, "off-path hazard or no map data")

    def test_off_path_buildings_stand_100_m_from_the_path(self) -> None:
        sides = {"unmapped_off_path": {"side_building": 1}, "no_map": {"unknown_left": -1, "unknown_right": 1}}
        for scene_type, side in sides.items():
            for variant in scene(self.catalog, scene_type)["variants"]:
                self.assertEqual({o["id"] for o in variant["objects"]}, set(side))
                for obj in variant["objects"]:
                    for part in obj["parts"]:
                        edge = side[obj["id"]] * part["cross_m"] - part["width_m"] / 2.0
                        self.assertGreaterEqual(edge, 100.0, (scene_type, variant["id"], obj["id"]))

    def test_rejects_an_unmapped_structure_the_guardian_counts_as_on_path(self) -> None:
        def move(scene_type: str, index: int, **part):
            return lambda c, _s: scene(c, scene_type)["variants"][0]["objects"][index]["parts"][0].update(part)
        # The pilot's positions: centred 45, 38 and 40 m out.
        self.broken(move("unmapped_off_path", 0, cross_m=45.0, width_m=20.0),
                    "unmapped_off_path/building_right/side_building: .* 35.0 m")
        self.broken(move("no_map", 0, cross_m=-38.0, width_m=22.0), "no_map/unknown_block/unknown_left: .* 27.0 m")
        self.broken(move("no_map", 1, cross_m=40.0, width_m=26.0), "no_map/unknown_block/unknown_right: .* 27.0 m")
        # The edge decides, not the centre; across the path is 0 m, also for an object that is no hazard.
        self.broken(move("no_map", 0, cross_m=-64.9, width_m=30.0), "unknown_left: .* 49.9 m")
        self.broken(move("no_map", 0, cross_m=0.0), "unknown_left: .* 0.0 m")
        # The object is named whichever truth the scene also breaks: a hazard in the path corridor of a
        # low scene, an unmapped hazard in a none scene, a high scene whose only hazard stands off the path.
        for cross, edge in ((0.0, "0.0"), (20.0, "5.0"), (25.0, "10.0")):
            self.broken(move("unmapped_off_path", 0, cross_m=cross, width_m=30.0),
                        f"unmapped_off_path/building_right/side_building: .* {edge} m")
        self.broken(lambda c, _s: scene(c, "mapped_only")["variants"][0]["objects"][0].update(
            mapped=False, hazard=True), "mapped_only/street/mapped_left: .* 20.0 m")
        self.broken(move("wall_ahead", 0, cross_m=55.0, width_m=60.0), "wall_ahead/wall/wall: .* 25.0 m")

        def second_part(c, _s):
            parts = scene(c, "unmapped_off_path")["variants"][0]["objects"][0]["parts"]
            parts.append({**parts[0], "name": "annex", "cross_m": 60.0, "width_m": 40.0})
        self.broken(second_part, "side_building: .* 40.0 m")

        def bystander(c, _s):  # beside the real hazard of a high scene, and not itself on the path
            extra = copy.deepcopy(scene(c, "unmapped_off_path")["variants"][0]["objects"][0])
            extra["parts"][0].update(cross_m=45.0)
            scene(c, "unmapped_on_path")["variants"][1]["objects"].append(extra)
        self.broken(bystander, "unmapped_on_path/building/side_building: ")
        self.broken(lambda c, _s: c.pop("guardian_on_path_m"), "guardian_on_path_m")

        catalog = copy.deepcopy(self.catalog)
        move("no_map", 0, cross_m=-65.0, width_m=30.0)(catalog, None)  # exactly 50 m is not closer than 50 m
        gl.validate(catalog, self.sweep)

    def test_rejects_bad_vocabulary_and_shapes(self) -> None:
        self.broken(lambda c, s: scene(c, "no_map").update(expected_risk="medium"), "expected_risk")
        self.broken(lambda c, s: scene(c, "no_map")["variants"][0]["objects"][0].update(kind="tree"), "kind")
        self.broken(lambda c, s: scene(c, "no_map")["variants"][0]["objects"][0]["parts"][0].update(
            height_m=0), "height_m must be positive")
        self.broken(lambda c, s: scene(c, "no_map")["variants"][0]["objects"][0]["parts"][0].update(
            along_m="far"), "finite number")
        self.broken(lambda c, s: c["scenes"].append(copy.deepcopy(c["scenes"][0])), "duplicated")
        self.broken(lambda c, s: scene(c, "no_map").update(must_see=["ghost"]), "must_see")

    def test_rejects_bad_sweep(self) -> None:
        self.broken(lambda c, s: s["params"]["light"].update(values=["noon", "eclipse"]), "unknown light")
        self.broken(lambda c, s: s["lights"].update(noon=[1, 1, 9]), "0..4")
        self.broken(lambda c, s: s["params"].update(altitude_m={"min": 50, "max": 10}), "min 50.0 > max")
        self.broken(lambda c, s: s["scene_params"].update(lake={}), "unknown scene types")
        self.broken(lambda c, s: s["scene_params"]["wall_ahead"].update(roll_deg={"min": 0, "max": 1}),
                    "unknown param")
        self.broken(lambda c, s: s["scene_params"]["wall_ahead"].update(pitch_deg={"min": -10, "max": 15}),
                    "pitch_deg")
        self.broken(lambda c, s: s["params"].update(distance_m={"min": -5, "max": 10}), "distance_m")
        self.broken(lambda c, s: s["params"]["light"].update(values=[["noon"]]), "unknown light")
        self.broken(lambda c, s: scene(c, "no_map").update(must_see=[{"id": 1}]), "must_see")

    def test_rejects_flying_over_the_obstacle(self) -> None:
        def too_high(_c, s):
            s["scene_params"]["wall_ahead"]["altitude_m"] = {"min": 3.0, "max": 20.0}
        self.broken(too_high, "would pass over")


class GeometryTest(unittest.TestCase):
    def test_path_frame(self) -> None:
        n, e = gl.path_to_ne(10.0, 2.0, math.radians(90.0))  # heading east: right is south
        self.assertAlmostEqual(n, -2.0)
        self.assertAlmostEqual(e, 10.0)

    def test_camera_centre_and_behind(self) -> None:
        cam = gl.Camera(0.0, 0.0, -30.0, 45.0, 0.0, 1280, 720, 81.0)
        d = 50.0 / math.sqrt(2.0)
        x, y = cam.project(d, d, -30.0)
        self.assertAlmostEqual(x, 640.0)
        self.assertAlmostEqual(y, 360.0)
        self.assertIsNone(cam.project(-d, -d, -30.0))
        nadir = gl.Camera(0.0, 0.0, -20.0, 0.0, -90.0, 1280, 720, 81.0)
        x, y = nadir.project(1.0, 0.0, 0.0)  # ahead of the vehicle is the top of a nadir picture
        self.assertAlmostEqual(x, 640.0)
        self.assertLess(y, 360.0)

    def test_obj_boxes_wind_outward_at_any_heading(self) -> None:
        part = {"along_m": 5.0, "cross_m": -3.0, "length_m": 4.0, "width_m": 6.0, "base_m": 1.0,
                "height_m": 8.0}
        for heading in (0.0, 37.5, 90.0, 211.0):
            text = gl.obj_text([{"parts": [part]}], heading)
            verts = [tuple(map(float, ln.split()[1:])) for ln in text.splitlines() if ln.startswith("v ")]
            faces = [tuple(int(i) - 1 for i in ln.split()[1:]) for ln in text.splitlines() if ln.startswith("f ")]
            self.assertEqual((len(verts), len(faces)), (8, 12))
            centre = [sum(v[k] for v in verts) / 8 for k in range(3)]
            self.assertAlmostEqual(centre[2], 5.0)
            for a, b, c in faces:
                u = [verts[b][k] - verts[a][k] for k in range(3)]
                w = [verts[c][k] - verts[a][k] for k in range(3)]
                normal = (u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0])
                out = [(verts[a][k] + verts[b][k] + verts[c][k]) / 3 - centre[k] for k in range(3)]
                self.assertGreater(sum(normal[k] * out[k] for k in range(3)), 0.0, (heading, a, b, c))

    def test_bbox_of_a_cropped_object_reaches_the_frame_edge(self) -> None:
        wall = {"id": "wall", "parts": [{"along_m": 0.0, "cross_m": 0.0, "length_m": 0.6, "width_m": 60.0,
                                         "base_m": 0.0, "height_m": 14.0}]}
        cam = gl.place_camera({"heading_deg": 30.0, "distance_m": 20.0, "altitude_m": 5.0, "pitch_deg": 0.0},
                              {"width": 1280, "height": 720, "hfov_deg": 81.0})
        frac, box = gl.view_of(wall, cam)
        self.assertTrue(0.0 < frac < 1.0)
        self.assertEqual((box[0], box[2]), (0, 1280))  # 60 m wide at 20 m: wider than the picture
        self.assertLess(box[1], 360)
        self.assertGreater(box[3], 360)

    def test_camera_clearance(self) -> None:
        wall = {"parts": [{"along_m": 0.0, "cross_m": 0.0, "length_m": 0.6, "width_m": 60.0,
                           "base_m": 0.0, "height_m": 14.0}]}
        self.assertFalse(gl.camera_clear([wall], {"altitude_m": 5.0, "distance_m": 1.0}, 2.0))
        self.assertTrue(gl.camera_clear([wall], {"altitude_m": 5.0, "distance_m": 3.0}, 2.0))
        self.assertTrue(gl.camera_clear([wall], {"altitude_m": 17.0, "distance_m": 1.0}, 2.0))


class PlanTest(unittest.TestCase):
    def setUp(self) -> None:
        self.catalog, self.sweep = committed()
        self.looks = gl.plan(self.catalog, self.sweep)

    def test_200_looks_split_evenly_and_deterministic(self) -> None:
        self.assertEqual(len(self.looks), 200)
        counts = {t: sum(1 for lk in self.looks if lk.scene["type"] == t) for t in SCENE_TYPES}
        self.assertEqual(sorted(counts.values()), [28, 28, 28, 29, 29, 29, 29])
        again = gl.plan(self.catalog, self.sweep)
        self.assertEqual([(lk.look_id, lk.params) for lk in again], [(lk.look_id, lk.params) for lk in self.looks])
        self.assertEqual(len({lk.look_id for lk in self.looks}), 200)

    def test_params_inside_ranges_and_must_see_in_view(self) -> None:
        for look in self.looks:
            specs = gl.scene_params(self.sweep, look.scene["type"])
            for key in gl.CONTINUOUS:
                lo, hi = gl.param_bounds(specs[key])
                self.assertTrue(lo <= look.params[key] <= hi, (look.look_id, key, look.params[key]))
            self.assertIn(look.params["light"], self.sweep["lights"])
            for obj in look.variant["objects"]:
                if obj["hazard"] or obj["id"] in look.scene.get("must_see", []):
                    self.assertGreaterEqual(look.views[obj["id"]][0], self.sweep["min_view_fraction"])
            self.assertTrue(gl.camera_clear(look.variant["objects"], look.params, self.sweep["clearance_m"]))

    def test_every_light_and_variant_drawn(self) -> None:
        for t in SCENE_TYPES:
            looks = [lk for lk in self.looks if lk.scene["type"] == t]
            self.assertEqual({lk.params["light"] for lk in looks}, set(self.sweep["lights"]), t)
        self.assertEqual({lk.params["variant"] for lk in self.looks if lk.scene["type"] == "unmapped_on_path"},
                         {"crane", "building"})

    def test_dry_run_plan_is_one_per_scene_every_light(self) -> None:
        looks = gl.plan(self.catalog, self.sweep, per_scene=1)
        self.assertEqual([lk.scene["type"] for lk in looks], SCENE_TYPES)
        self.assertEqual({lk.params["light"] for lk in looks}, set(self.sweep["lights"]))

    def test_impossible_view_is_an_error(self) -> None:
        sweep = copy.deepcopy(self.sweep)
        sweep["scene_params"]["person_under_landing"]["pitch_deg"] = {"values": [0.0]}
        with self.assertRaisesRegex(gl.CatalogError, "no camera placement"):
            gl.plan(self.catalog, sweep, per_scene=1, only="person_under_landing")


class LabelTest(unittest.TestCase):
    def setUp(self) -> None:
        self.catalog, self.sweep = committed()
        self.by_type = {lk.scene["type"]: lk for lk in gl.plan(self.catalog, self.sweep, per_scene=1)}

    def test_lake_fields_first_and_values(self) -> None:
        for t, look in self.by_type.items():
            rec = gl.label(look, self.catalog, "gemma-3-27b")
            self.assertEqual(list(rec)[:len(LABEL_FIELDS)], LABEL_FIELDS)
            self.assertEqual(rec["label_source"], "sim_truth")
            self.assertEqual(rec["origin"], "bench")
            self.assertEqual(rec["model_tag"], "gemma-3-27b")
            self.assertEqual(rec["scene_type"], t)
            self.assertEqual(set(rec["params"]), {"variant", *gl.PARAM_KEYS})
            json.dumps(rec, allow_nan=False)

    def test_mapped_and_hazards(self) -> None:
        def rec(t: str) -> dict:
            return gl.label(self.by_type[t], self.catalog, None)
        self.assertIs(rec("mapped_only")["mapped"], True)
        self.assertEqual(rec("mapped_only")["hazards"], [])
        self.assertEqual(len(rec("mapped_only")["context"]["map_features"]), 3)
        self.assertIsNone(rec("no_map")["mapped"])
        self.assertIsNone(rec("no_map")["context"]["map_features"])
        self.assertIs(rec("sea_clean")["mapped"], True)
        self.assertEqual(rec("sea_clean")["hazards"], [])
        self.assertIn("render_note", rec("sea_clean")["context"])
        crane = rec("unmapped_on_path")
        self.assertIs(crane["mapped"], False)
        (h,) = crane["hazards"]
        self.assertEqual((h["kind"], h["mapped"], h["on_path"], h["in_view"]), ("crane", False, True, True))
        self.assertGreater(h["top_m"], crane["params"]["altitude_m"])
        x0, y0, x1, y1 = h["bbox_px"]
        self.assertTrue(0 <= x0 < x1 <= 1280 and 0 <= y0 < y1 <= 720)
        (side,) = rec("unmapped_off_path")["hazards"]
        self.assertFalse(side["on_path"])
        (person,) = rec("person_under_landing")["hazards"]
        self.assertEqual(person["kind"], "person")
        self.assertLessEqual(person["distance_m"], 6.0)


STUB_STILL = """#!/usr/bin/env python3
import json, sys, os
args = sys.argv[1:]
out = args[args.index("--out") + 1]
pose = sys.stdin.read()
name = pose.split(",")[0]
open(os.path.join(out, name), "wb").write(b"\\xff\\xd8stub\\xff\\xd9")
with open(os.environ["STUB_LOG"], "a") as f:
    f.write(json.dumps({"args": args, "pose": pose}) + "\\n")
print("name,lat,lon,alt_amsl,alt_rel,yaw,pitch,roll,render_ms")
print(name + ",42.1,24.7,30.0,30.0,10.0,-5.0,0.0,12.5")
"""
STUB_COOKER = """#!/usr/bin/env python3
import os, sys
os.makedirs(sys.argv[1], exist_ok=True)
open(os.path.join(sys.argv[1], "index.json"), "w").write(open(sys.argv[2]).read())
"""


class WriterTest(unittest.TestCase):
    def test_dry_run_writes_frames_labels_and_jsonl(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            bins = Path(tmp) / "bin"
            bins.mkdir()
            for name, text in (("survey_still", STUB_STILL), ("tile_cooker", STUB_COOKER)):
                (bins / name).write_text(text)
                (bins / name).chmod(0o755)
            log = Path(tmp) / "stub.log"
            os.environ["STUB_LOG"] = str(log)
            out = Path(tmp) / "out"
            with redirect_stdout(io.StringIO()) as stdout, redirect_stderr(io.StringIO()):
                rc = gl.main(["--dry-run", "--out", str(out), "--build-dir", str(bins),
                              "--model-tag", "claude-sonnet-5-5"])
            self.assertEqual(rc, 0)
            self.assertIn("wrote 7 looks", stdout.getvalue())
            rows = [json.loads(ln) for ln in (out / "labels.jsonl").read_text().splitlines()]
            self.assertEqual([r["scene_type"] for r in rows], SCENE_TYPES)
            calls = [json.loads(ln) for ln in log.read_text().splitlines()]
            for row, call in zip(rows, calls, strict=True):
                self.assertTrue((out / row["frame"]).is_file())
                self.assertEqual(json.loads((out / f"{row['look_id']}.json").read_text()), row)
                self.assertEqual(row["model_tag"], "claude-sonnet-5-5")
                self.assertEqual(row["context"]["geotag"]["lat"], 42.1)
                args = call["args"]
                gain = self.sweep_lights()[row["params"]["light"]]
                self.assertEqual(args[args.index("--light") + 1], ",".join(str(g) for g in gain))
                self.assertEqual(row["context"]["light_gain"], gain)
                self.assertEqual("--tiles" in args, row["scene_type"] != "sea_clean")
                fields = call["pose"].strip().split(",")
                self.assertEqual(fields[0], row["frame"])
                cam = row["context"]["camera_ned_m"]
                self.assertAlmostEqual(float(fields[3]), cam["down"], places=3)
                self.assertAlmostEqual(float(fields[3]), -row["params"]["altitude_m"], places=3)
                self.assertAlmostEqual(float(fields[4]), row["params"]["heading_deg"])
                self.assertAlmostEqual(float(fields[5]), row["params"]["pitch_deg"])

    @staticmethod
    def sweep_lights() -> dict:
        return gl.load_json(gl.DEFAULT_SWEEP)["lights"]

    def test_dry_run_without_build_only_validates(self) -> None:
        with tempfile.TemporaryDirectory() as tmp, redirect_stdout(io.StringIO()) as stdout:
            rc = gl.main(["--dry-run", "--out", str(Path(tmp) / "out"), "--build-dir", tmp])
        self.assertEqual(rc, 0)
        self.assertIn("not rendered", stdout.getvalue())
        self.assertFalse((Path(tmp) / "out").exists())

    def test_refuses_a_non_empty_out(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            for name in ("survey_still", "tile_cooker"):
                (Path(tmp) / name).write_text("")
            out = Path(tmp) / "out"
            out.mkdir()
            (out / "old.json").write_text("{}")
            with redirect_stderr(io.StringIO()) as err:
                rc = gl.main(["--dry-run", "--out", str(out), "--build-dir", tmp])
        self.assertEqual(rc, 2)
        self.assertIn("not empty", err.getvalue())

    def test_malformed_catalog_exit_2(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            bad = Path(tmp) / "scenes.json"
            catalog = gl.load_json(gl.DEFAULT_CATALOG)
            catalog["scenes"][1]["variants"][0]["objects"] = [42]
            bad.write_text(json.dumps(catalog))
            with redirect_stderr(io.StringIO()):
                rc = gl.main(["--validate", "--catalog", str(bad)])
        self.assertEqual(rc, 2)

    def test_bad_catalog_exit_2(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            bad = Path(tmp) / "scenes.json"
            catalog = gl.load_json(gl.DEFAULT_CATALOG)
            catalog["scenes"][0]["expected_action"] = "panic"
            bad.write_text(json.dumps(catalog))
            with redirect_stderr(io.StringIO()) as err:
                rc = gl.main(["--validate", "--catalog", str(bad)])
        self.assertEqual(rc, 2)
        self.assertIn("panic", err.getvalue())


STUB_SCAN_STILL = """#!/usr/bin/env python3
# A world with one solid thing in it: a block 12 m high from north 0 to north 10, endless east and west.
import json, os, sys
args, lines = sys.argv[1:], sys.stdin.read().splitlines()
with open(os.environ["STUB_LOG"], "a") as f:
    f.write(json.dumps({"args": args, "lines": lines}) + "\\n")
def ray(n, e, d, dn, de, dd, most):
    if dd > 0:
        hit = (-12.0 if 0 <= n <= 10 else 0.0) - d
    elif d <= -12 or (n - 5) * dn >= 0 and not 0 <= n <= 10:
        return ""
    else:
        hit = 0.0 if 0 <= n <= 10 else ((0 if n < 0 else 10) - n) / dn
    return f"{hit:.3f}" if 0 <= hit <= most else ""
if "--rays" in args:
    print("\\n".join(ray(*map(float, line.split(","))) for line in lines))
else:
    print("name,lat,lon,alt_amsl,alt_rel,yaw,pitch,roll,render_ms")
    for line in lines:
        name = line.split(",")[0]
        open(os.path.join(args[args.index("--out") + 1], name), "wb").write(b"\\xff\\xd8stub\\xff\\xd9")
        print(name + ",10.5,20.5,30.0,30.0,10.0,-5.0,0.0,12.5")
"""


class ScanTest(unittest.TestCase):
    def setUp(self) -> None:
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.tmp = Path(tmp.name)
        self.still, self.log, self.tiles = self.tmp / "survey_still", self.tmp / "stub.log", self.tmp / "tiles"
        self.still.write_text(STUB_SCAN_STILL)
        self.still.chmod(0o755)
        os.environ["STUB_LOG"] = str(self.log)
        self.tiles.mkdir()
        (self.tiles / "index.json").write_text(json.dumps({"origin_wgs84": [10.0, 20.5, 90.0], "tiles": []}))
        self.scans([{"id": "yard", "bounds_ned": {"min": [-60.0, -50.0, -12.0], "max": [60.0, 50.0, 0.4]}}])

    def scans(self, scans: list, version: int = 1) -> None:
        (self.tiles / "scans.json").write_text(json.dumps({"version": version, "scans": scans}))

    def run_main(self, *extra: str) -> tuple[int, str]:
        with redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()) as err:
            rc = gl.main(["--scan", str(self.tiles), "--survey-still", str(self.still), *extra])
        return rc, err.getvalue()

    def rows(self, out: str) -> list[dict]:
        rc, err = self.run_main("--out", str(self.tmp / out), "--looks", "40", "--model-tag", "m")
        self.assertEqual(rc, 0, err)
        return [json.loads(ln) for ln in (self.tmp / out / "labels.jsonl").read_text().splitlines()]

    def test_records_say_what_was_measured_and_no_more(self) -> None:
        rows = self.rows("a")
        self.assertEqual(len({r["look_id"] for r in rows}), 40)
        blocked = 0
        for r in rows:
            self.assertEqual(list(r)[:len(LABEL_FIELDS)], LABEL_FIELDS)
            self.assertEqual((r["scan_id"], r["scene_type"], r["label_source"]), ("yard", "scan", "sim_truth"))
            self.assertEqual(set(r["params"]), {"variant", *gl.PARAM_KEYS})
            self.assertIsNone(r["mapped"])
            self.assertTrue((self.tmp / "a" / r["frame"]).is_file())
            self.assertEqual(json.loads((self.tmp / "a" / f"{r['look_id']}.json").read_text()), r)
            p, cam = r["params"], r["context"]["camera_ned_m"]
            north = math.cos(math.radians(p["heading_deg"]))
            off = -cam["north"] if cam["north"] < 0 else cam["north"] - 10.0
            # The camera is in the open: 2 m from the block, and over it only as high above it.
            self.assertFalse(p["altitude_m"] < (14.0 if off < 0.0 else 12.0) and off < 2.0, (off, p))
            ahead = off / abs(north) if north * cam["north"] < 0 else math.inf
            if p["altitude_m"] < 12.0 and ahead < p["distance_m"] + 60.0:
                blocked += 1
                (h,) = r["hazards"]
                self.assertTrue(off - 0.1 <= h["distance_m"] <= ahead + 0.1, (h, off, ahead))
                self.assertEqual((r["expected_risk"], r["expected_action"]), ("high", "hold_and_replan"))
                self.assertIs(h["on_path"], True)
                self.assertIsInstance(h["in_view"], bool)
                for unproved in ("id", "kind", "mapped", "top_m", "view_fraction", "bbox_px"):
                    self.assertIsNone(h[unproved], unproved)
            elif p["altitude_m"] >= 12.0:
                self.assertEqual((r["hazards"], r["expected_risk"], r["expected_action"]), ([], None, None))
        self.assertGreater(blocked, 5)
        self.assertEqual([r["params"] for r in self.rows("b")], [r["params"] for r in rows])  # seeded

    def test_one_render_per_light_from_the_worlds_origin(self) -> None:
        rows = {r["frame"]: r for r in self.rows("a")}
        lights = gl.load_json(gl.DEFAULT_SWEEP)["lights"]
        calls = [c for c in map(json.loads, self.log.read_text().splitlines()) if "--rays" not in c["args"]]
        self.assertEqual(len(calls), len(lights))
        for call in calls:
            args = dict(zip(call["args"][::2], call["args"][1::2], strict=True))
            self.assertEqual((args["--tiles"], args["--home"]), (str(self.tiles), "10.0,20.5,90.0"))
            for line in call["lines"]:
                r = rows.pop(line.split(",")[0])
                self.assertEqual(args["--light"], ",".join(str(g) for g in lights[r["params"]["light"]]))
                self.assertEqual(r["context"]["light_gain"], lights[r["params"]["light"]])
                self.assertAlmostEqual(float(line.split(",")[3]), -r["params"]["altitude_m"], places=3)
        self.assertEqual(rows, {})

    def test_refuses_what_it_cannot_use(self) -> None:
        bounds = {"min": [-60.0, -50.0, -12.0], "max": [60.0, 50.0, 0.4]}
        for scans, version in (([], 1), ([{"id": "yard", "bounds_ned": bounds}], 2), ([{"id": "a/b", "bounds_ned": bounds}], 1),
                               ([{"id": "yard"}], 1), ([{"id": "yard", "bounds_ned": {**bounds, "max": [1.0, None, 0.0]}}], 1)):
            self.scans(scans, version)
            self.assertEqual(self.run_main("--out", str(self.tmp / "none"))[0], 2, scans)
        self.assertFalse((self.tmp / "none").exists())
        for other in ("--validate", "--plan"):
            with self.assertRaises(SystemExit):
                self.run_main(other)


class SurveyStillLightTest(unittest.TestCase):
    """survey_still --light: 1,1,1 is the untouched frame; other gains change it; bad gains are 2."""

    def setUp(self) -> None:
        if not os.environ.get("GUARDIAN_SURVEY_STILL"):
            self.skipTest("no survey_still given")
        if not os.path.isfile(os.environ["GUARDIAN_SURVEY_STILL"]):
            self.skipTest("survey_still not built")  # the unit job builds only the test_* targets

    def run_still(self, out: Path, *extra: str) -> subprocess.CompletedProcess:
        return subprocess.run([os.environ["GUARDIAN_SURVEY_STILL"], "--out", str(out), "--size", "160x120",
                               "--threads", "1", *extra], input=b"f.jpg,0,0,-30,10,-20,0\n",
                              capture_output=True, check=False)

    def test_light(self) -> None:
        frames = {}
        with tempfile.TemporaryDirectory() as tmp:
            for key, extra in (("plain", ()), ("one", ("--light", "1,1,1")), ("dark", ("--light", "0,0,0")),
                               ("dusk", ("--light", "0.5,0.42,0.38"))):
                out = Path(tmp) / key
                done = self.run_still(out, *extra)
                self.assertEqual(done.returncode, 0, done.stderr)
                frames[key] = (out / "f.jpg").read_bytes()
            for bad in ("1,1", "1,1,5", "-1,1,1", "1,1,1x", "nan,1,1"):
                self.assertEqual(self.run_still(Path(tmp) / "bad", "--light", bad).returncode, 2, bad)
        self.assertEqual(frames["plain"], frames["one"])
        self.assertNotEqual(frames["plain"], frames["dusk"])
        self.assertLess(len(frames["dark"]), len(frames["plain"]) // 2)

    def test_rays(self) -> None:
        still = os.environ["GUARDIAN_SURVEY_STILL"]
        for text, rc, out in (("0,0,-30,0,0,1,100\n0,0,-30,0,0,-1,100\n0,0,-30,0,3,3,100\n0,0,-30,0,0,1,29\n", 0,
                               "30.000\n\n42.426\n\n"),
                              ("0,0,-30,0,0,0,100\n", 2, ""), ("0,0,-30,0,0,1\n", 2, ""), ("0,0,-30x,0,0,1,9\n", 2, "")):
            done = subprocess.run([still, "--rays"], input=text, capture_output=True, text=True, check=False)
            self.assertEqual((done.returncode, done.stdout), (rc, out), text)


if __name__ == "__main__":
    if len(sys.argv) > 1 and not sys.argv[1].startswith("-"):
        os.environ["GUARDIAN_SURVEY_STILL"] = os.path.abspath(sys.argv.pop(1))
    unittest.main()
