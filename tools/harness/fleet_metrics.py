#!/usr/bin/env python3
"""Fleet bench metrics (TASK-3080): separation, crashes and alert scoring on ground truth.

Stdlib only, no simulator and no MAVLink: fleet_bench.py feeds it skysim's truth log and
collision counters, tests/fleet_metrics_test.py feeds it synthetic tracks.

Definitions (also in tools/harness/README.md, "Fleet deconfliction bench"):
- Loss of separation (LoS): two vehicles closer than pz_h_m horizontally AND pz_v_m
  vertically in the same sample. A LoS pair counts once however often it happens (BlueSky's
  unique_los_pairs); an episode is one unbroken run of LoS samples of one pair.
- Mid-air crash: skysim's midair_collisions counter rose on both vehicles of a pair whose
  truth positions came within contact_m of each other within match_s of the rise.
- Building crash: a vehicle's building_contacts counter rose.
- Alert lead time: event time minus the earliest alert naming the event's vehicles in
  [event - (lookahead + margin), event]; no such alert means the event was missed.
- False alarm: an alert (the first line of its id) with no LoS episode or crash of its
  vehicles in [alert, alert + lookahead + margin].
"""
from __future__ import annotations

import gzip
import json
import math
import re
from collections.abc import Iterable, Iterator
from dataclasses import dataclass, field
from datetime import datetime, timezone

Pos = tuple[float, float, float]  # north, east, altitude above the anchor (up), metres
Pair = tuple[str, str]


def pair_key(a: str, b: str) -> Pair:
    return (a, b) if a < b else (b, a)


@dataclass
class Episode:
    a: str
    b: str
    start: float
    end: float
    min_h_m: float
    min_v_m: float


@dataclass
class Event:
    """A ground-truth event an alert should have predicted: a LoS episode or a crash."""

    kind: str  # "los" | "midair" | "building"
    vehicles: tuple[str, ...]
    t: float
    t_end: float


@dataclass
class SeparationTracker:
    """Streams truth samples; keeps LoS episodes, minimum separations and touches."""

    pz_h_m: float = 30.0
    pz_v_m: float = 15.0
    contact_m: float = 1.0
    cell_m: float = 100.0         # grid for candidate pairs; exact below this distance
    coarse_every_s: float = 1.0   # all-pairs pass for the fleet minimum beyond cell_m
    open_eps: dict[Pair, Episode] = field(default_factory=dict)
    episodes: list[Episode] = field(default_factory=list)
    touches: dict[Pair, list[list[float]]] = field(default_factory=dict)  # [start, end, min_d]
    min_h: tuple[float, Pair | None, float] = (math.inf, None, 0.0)
    min_3d: tuple[float, Pair | None, float] = (math.inf, None, 0.0)
    samples: int = 0
    t_first: float | None = None
    t_last: float | None = None
    _last_coarse: float = -math.inf
    _prev_t: float = -math.inf
    _last_touch: dict[Pair, float] = field(default_factory=dict)

    def _candidates(self, pos: dict[str, Pos]) -> Iterator[Pair]:
        cell = max(self.cell_m, self.pz_h_m, 1.0)
        grid: dict[tuple[int, int], list[str]] = {}
        for name, (n, e, _) in pos.items():
            grid.setdefault((math.floor(n / cell), math.floor(e / cell)), []).append(name)
        for (ci, cj), names in grid.items():
            for di in (-1, 0, 1):
                for dj in (-1, 0, 1):
                    other = grid.get((ci + di, cj + dj))
                    if not other:
                        continue
                    for a in names:
                        for b in other:
                            if a < b:
                                yield (a, b)

    def _measure(self, t: float, a: str, b: str, pa: Pos, pb: Pos) -> tuple[float, float]:
        dh = math.hypot(pa[0] - pb[0], pa[1] - pb[1])
        dv = abs(pa[2] - pb[2])
        if dh < self.min_h[0]:
            self.min_h = (dh, (a, b), t)
        d3 = math.hypot(dh, dv)
        if d3 < self.min_3d[0]:
            self.min_3d = (d3, (a, b), t)
        return dh, dv

    def add(self, t: float, pos: dict[str, Pos]) -> None:
        self.samples += 1
        if self.t_first is None:
            self.t_first = t
        self.t_last = t
        in_los: dict[Pair, tuple[float, float]] = {}
        for a, b in self._candidates(pos):
            pa, pb = pos[a], pos[b]
            dh, dv = self._measure(t, a, b, pa, pb)
            if dh < self.pz_h_m and dv < self.pz_v_m:
                in_los[(a, b)] = (dh, dv)
            d3 = math.hypot(dh, dv)
            if d3 < self.contact_m:
                runs = self.touches.setdefault((a, b), [])
                if runs and self._last_touch.get((a, b)) == self._prev_t:
                    runs[-1][1] = t
                    runs[-1][2] = min(runs[-1][2], d3)
                else:
                    runs.append([t, t, d3])
                self._last_touch[(a, b)] = t
        if t - self._last_coarse >= self.coarse_every_s:
            self._last_coarse = t
            names = sorted(pos)
            for i, a in enumerate(names):
                for b in names[i + 1:]:
                    self._measure(t, a, b, pos[a], pos[b])
        for key, (dh, dv) in in_los.items():
            ep = self.open_eps.get(key)
            if ep is None:
                self.open_eps[key] = Episode(key[0], key[1], t, t, dh, dv)
            else:
                ep.end = t
                ep.min_h_m = min(ep.min_h_m, dh)
                ep.min_v_m = min(ep.min_v_m, dv)
        for key in [k for k in self.open_eps if k not in in_los]:
            self.episodes.append(self.open_eps.pop(key))
        self._prev_t = t

    def finish(self) -> None:
        self.episodes.extend(self.open_eps.values())
        self.open_eps.clear()
        self.episodes.sort(key=lambda e: (e.start, e.a, e.b))


# --- skysim counters (GET /vehicles polled by the bench) -------------------------------------

def counter_rises(polls: list[tuple[float, dict[str, int]]], merge_s: float = 2.0
                  ) -> dict[str, list[tuple[float, float]]]:
    """Per vehicle, the (previous poll, this poll) sim-time intervals in which a counter rose.

    `polls` is [(sim_t, {vehicle: counter})] in time order. Rises closer than merge_s to the
    previous one (one impact makes several contact manifolds) are merged into it.
    """
    out: dict[str, list[tuple[float, float]]] = {}
    prev_t: float | None = None
    prev: dict[str, int] = {}
    for t, counts in polls:
        for name, c in counts.items():
            if prev_t is not None and name in prev and c > prev[name]:
                rises = out.setdefault(name, [])
                if rises and prev_t - rises[-1][1] <= merge_s:
                    rises[-1] = (rises[-1][0], t)
                else:
                    rises.append((prev_t, t))
        prev_t = t
        prev = dict(counts)
    return out


def _overlaps(a0: float, a1: float, b0: float, b1: float) -> bool:
    return a0 <= b1 and b0 <= a1


def crash_events(tracker: SeparationTracker, midair_rises: dict[str, list[tuple[float, float]]],
                 building_rises: dict[str, list[tuple[float, float]]], t_from: float, t_to: float,
                 match_s: float = 1.5
                 ) -> tuple[list[Event], list[Event], list[Event], list[Event]]:
    """(mid-air crashes by pair, building crashes, mid-air rises no truth touch explains,
    building contacts of wrecks: after the vehicle's own mid-air crash).

    A pair crash needs a truth touch (< contact_m) AND a midair_collisions rise on both
    vehicles within match_s of it: a near miss alone is not a crash, and skysim's counter
    alone does not say who hit whom. Rises of one vehicle less than merge_s apart are one
    impact (see counter_rises). A vehicle's first building contact is a building crash
    unless it already crashed mid-air: then it is the wreck coming down on a roof.
    """
    midair: list[Event] = []
    explained: set[tuple[str, int]] = set()
    runs = sorted((t0, t1, a, b) for (a, b), rs in tracker.touches.items() for t0, t1, _ in rs)
    for t0, t1, a, b in runs:  # earliest touch first
        if t1 < t_from or t0 > t_to:
            continue
        hits = {}
        for v in (a, b):
            for idx, (r0, r1) in enumerate(midair_rises.get(v, [])):
                if _overlaps(t0 - match_s, t1 + match_s, r0, r1):
                    hits[v] = idx
                    break
        # Both counters rose, and at least one rise is new: a touch that only re-uses rises
        # already explained is the same impact (or the wreck settling), not another crash.
        if len(hits) == 2 and any((v, i) not in explained for v, i in hits.items()):
            midair.append(Event("midair", (a, b), t0, t1))
            explained.update(hits.items())
    unexplained = [Event("midair", (v,), r1, r1)
                   for v, rises in sorted(midair_rises.items())
                   for i, (r0, r1) in enumerate(rises)
                   if (v, i) not in explained and t_from <= r1 <= t_to]
    first_midair: dict[str, float] = {}
    for e in midair + unexplained:
        for v in e.vehicles:
            first_midair[v] = min(first_midair.get(v, math.inf), e.t)
    building, wrecks = [], []
    for v, rises in sorted(building_rises.items()):
        inside = [(r0, r1) for r0, r1 in rises if t_from <= r1 <= t_to]
        if inside:
            r0, r1 = inside[0]
            ev = Event("building", (v,), r1, r1)
            (wrecks if first_midair.get(v, math.inf) <= r1 else building).append(ev)
    midair.sort(key=lambda e: e.t)
    building.sort(key=lambda e: e.t)
    return midair, building, unexplained, wrecks


# --- truth log --------------------------------------------------------------------------------

def read_truth(lines: Iterable[str], names: dict[int, str], hz: float,
               t_from: float = -math.inf, t_to: float = math.inf
               ) -> Iterator[tuple[float, dict[str, Pos]]]:
    """Samples of skysim's --truth-log ("t,vehicle,north,east,down" per vehicle per tick).

    Keeps the first tick at or after every 1/hz seconds within [t_from, t_to]; vehicle
    indices are mapped to names (indices not in `names` are dropped). Altitude is -down.
    """
    period = 1.0 / hz if hz > 0 else 0.0
    next_t = -math.inf
    cur_ts = None
    keep = False
    t = 0.0
    sample: dict[str, Pos] = {}
    for line in lines:
        ts, _, rest = line.partition(",")
        if ts != cur_ts:
            if keep and sample:
                yield t, sample
            cur_ts = ts
            try:
                t = float(ts)
            except ValueError:  # header
                keep = False
                continue
            keep = t_from <= t <= t_to and t >= next_t - 1e-9
            if keep:
                # A regular 1/hz grid; after a gap in the log, restart the grid at this tick.
                next_t = next_t + period if next_t + period > t else t + period
                sample = {}
            if t > t_to:
                break
        if keep:
            idx, n, e, d = rest.split(",")
            name = names.get(int(idx))
            if name is not None:
                sample[name] = (float(n), float(e), -float(d))
    if keep and sample:
        yield t, sample


def open_text(path: str):
    return gzip.open(path, "rt") if path.endswith(".gz") else open(path)


# --- alerts (gateway AIRSPACE_BENCH_LOG, see the TASK-3076 contract "Bench hook") -------------

def parse_ts(value: object) -> float:
    """Epoch seconds from an ISO 8601 string (Z or offset; naive means UTC; fractions past
    microseconds dropped) or a number, also as a string (seconds, or milliseconds when
    larger than 1e11). ValueError when it is neither."""
    if isinstance(value, str):
        try:
            value = float(value)
        except ValueError:
            pass
    if isinstance(value, (int, float)) and not isinstance(value, bool):
        return float(value) / 1000.0 if value > 1e11 else float(value)
    text = str(value).strip()
    if text.endswith("Z"):
        text = text[:-1] + "+00:00"
    text = re.sub(r"(\.\d{6})\d+", r"\1", text)  # nanoseconds -> microseconds
    dt = datetime.fromisoformat(text)
    if dt.tzinfo is None:
        dt = dt.replace(tzinfo=timezone.utc)
    return dt.timestamp()


class TimeMap:
    """Wall clock -> sim time, piecewise linear through the bench's (wall, sim) samples."""

    def __init__(self, points: list[tuple[float, float]]):
        self.points = sorted(points)
        if not self.points:
            raise ValueError("no (wall, sim) samples")

    def sim(self, wall: float) -> float:
        p = self.points
        if len(p) == 1:
            return p[0][1] + (wall - p[0][0])
        if wall <= p[0][0]:
            (w0, s0), (w1, s1) = p[0], p[1]
        elif wall >= p[-1][0]:
            (w0, s0), (w1, s1) = p[-2], p[-1]
        else:
            lo, hi = 0, len(p) - 1
            while hi - lo > 1:
                mid = (lo + hi) // 2
                if p[mid][0] <= wall:
                    lo = mid
                else:
                    hi = mid
            (w0, s0), (w1, s1) = p[lo], p[hi]
        rate = (s1 - s0) / (w1 - w0) if w1 > w0 else 1.0
        return s0 + (wall - w0) * rate


def load_alerts(lines: Iterable[str]) -> list[dict]:
    out = []
    for line in lines:
        line = line.strip()
        if line:
            out.append(json.loads(line))
    return out


def score_alerts(records: list[dict], events: list[Event], to_sim: TimeMap,
                 resolve: dict[str, str], lookahead_s: float, t_from: float, t_to: float,
                 margin_s: float = 10.0) -> dict:
    """Lead time per event and false alarms per alert.

    `resolve` maps the gateway's drone ids (as strings) to bench vehicle names. Alerts whose
    kind skysim has no truth for (geofence, conformance) are counted but not scored.
    """
    window = lookahead_s + margin_s
    first: dict[str, dict] = {}
    resolutions = bad = 0
    for rec in records:
        if rec.get("type") == "resolution":
            resolutions += 1
            continue
        if rec.get("type") != "alert":
            continue
        aid = str(rec.get("id", len(first)))
        try:
            t = to_sim.sim(parse_ts(rec["ts"]))
        except (KeyError, TypeError, ValueError):
            bad += 1  # counted, not fatal: one odd line must not lose the run's scoring
            continue
        if aid not in first or t < first[aid]["t"]:
            first[aid] = {"id": aid, "t": t, "kind": rec.get("kind", "drone"),
                          "level": rec.get("level"),
                          "raw_ids": [str(d) for d in rec.get("drone_ids", [])]}
    alerts, early, unmatched_ids, outside = [], [], set(), 0
    for a in sorted(first.values(), key=lambda x: x["t"]):
        names = []
        for d in a["raw_ids"]:
            if d in resolve:
                names.append(resolve[d])
            else:
                unmatched_ids.add(d)
        a["vehicles"] = sorted(set(names))
        if not t_from <= a["t"] <= t_to:
            outside += 1
            if t_from - window <= a["t"] < t_from:
                early.append(a)  # may predict an event at or just after GO, never a false alarm
            continue
        alerts.append(a)

    def covers(alert: dict, ev: Event) -> bool:
        al, ev_set = set(alert["vehicles"]), set(ev.vehicles)
        if not al:
            return False
        if ev.kind == "building":
            return alert["kind"] == "building" and ev_set <= al
        return alert["kind"] == "drone" and ev_set <= al  # the alert names every drone

    scored_events = []
    for ev in events:
        cands = [a["t"] for a in early + alerts
                 if covers(a, ev) and ev.t - window <= a["t"] <= ev.t]
        lead = round(ev.t - min(cands), 2) if cands else None
        scored_events.append({"kind": ev.kind, "vehicles": list(ev.vehicles),
                              "t": round(ev.t - t_from, 2), "lead_s": lead})
    false_alarms, unscored, true_alerts = [], 0, 0
    for a in alerts:
        if a["kind"] not in ("drone", "building"):
            unscored += 1
            continue
        hit = any(covers(a, ev) and _overlaps(a["t"], a["t"] + window, ev.t, ev.t_end)
                  for ev in events)
        if hit:
            true_alerts += 1
        else:
            false_alarms.append({"id": a["id"], "t": round(a["t"] - t_from, 2),
                                 "kind": a["kind"], "vehicles": a["vehicles"]})
    leads = sorted(e["lead_s"] for e in scored_events if e["lead_s"] is not None)
    return {
        "alerts": len(alerts),
        "alerts_outside_window": outside,
        "alerts_unscored_kind": unscored,
        "resolution_records": resolutions,
        "bad_records": bad,
        "unmatched_drone_ids": sorted(unmatched_ids),
        "events": len(scored_events),
        "predicted": len(leads),
        "missed": len(scored_events) - len(leads),
        "predicted_ge_10s": sum(1 for x in leads if x >= 10.0),
        "lead_min_s": leads[0] if leads else None,
        "lead_median_s": leads[len(leads) // 2] if leads else None,
        "true_alerts": true_alerts,
        "false_alarms": len(false_alarms),
        "false_alarm_list": false_alarms,
        "per_event": scored_events,
    }


# --- one run's summary ------------------------------------------------------------------------

def summarize(tracker: SeparationTracker, midair: list[Event], building: list[Event],
              unexplained: list[Event], t0: float, intended: set[Pair],
              wrecks: list[Event] | None = None) -> dict:
    eps = tracker.episodes
    pairs = sorted({(e.a, e.b) for e in eps})
    unintended = [p for p in pairs if p not in intended]
    mh, mh_pair, mh_t = tracker.min_h
    m3, m3_pair, m3_t = tracker.min_3d
    crashed = sorted({v for e in midair + unexplained for v in e.vehicles})
    return {
        "crashes": {
            "midair_pairs": len({e.vehicles for e in midair}),
            "midair_events": len(midair),
            "midair_vehicles": len(crashed),
            "building": len(building),
            "midair": [{"vehicles": list(e.vehicles), "t": round(e.t - t0, 2)} for e in midair],
            "midair_unattributed": [{"vehicle": e.vehicles[0], "t": round(e.t - t0, 2)}
                                    for e in unexplained],
            "building_list": [{"vehicle": e.vehicles[0], "t": round(e.t - t0, 2)}
                              for e in building],
            "wreck_on_building": [{"vehicle": e.vehicles[0], "t": round(e.t - t0, 2)}
                                  for e in wrecks or []],
        },
        "los": {
            "pairs": len(pairs),
            "pairs_unintended": len(unintended),
            "episodes": len(eps),
            "list": [{"vehicles": [e.a, e.b], "start": round(e.start - t0, 2),
                      "end": round(e.end - t0, 2), "min_h_m": round(e.min_h_m, 2),
                      "min_v_m": round(e.min_v_m, 2), "intended": (e.a, e.b) in intended}
                     for e in eps],
        },
        "min_separation": {
            "horizontal_m": round(mh, 2) if mh_pair else None,
            "horizontal_pair": list(mh_pair) if mh_pair else None,
            "horizontal_t": round(mh_t - t0, 2) if mh_pair else None,
            "3d_m": round(m3, 2) if m3_pair else None,
            "3d_pair": list(m3_pair) if m3_pair else None,
            "3d_t": round(m3_t - t0, 2) if m3_pair else None,
        },
        "truth_samples": tracker.samples,
    }


def los_events(tracker: SeparationTracker, intended: set[Pair]) -> list[Event]:
    return [Event("los", (e.a, e.b), e.start, e.end) for e in tracker.episodes
            if (e.a, e.b) not in intended]


# --- markdown ---------------------------------------------------------------------------------

def _fmt(v: object, unit: str = "") -> str:
    if v is None:
        return "–"
    if isinstance(v, float):
        return f"{v:.2f}{unit}" if abs(v) < 10 else f"{v:.1f}{unit}"
    return f"{v}{unit}"


def markdown_table(runs: list[dict]) -> str:
    head = ("| Scenario | Drones | Ran | Mid-air crashes (events / drones) | Building crashes | "
            "LoS pairs (unintended) | Min horizontal sep | Min 3D sep | Missions finished | "
            "BlueSky A) LoS pairs / min sep |\n|---|---|---|---|---|---|---|---|---|---|\n")
    rows = []
    for r in runs:
        ref = r.get("bluesky_reference")
        ref_s = f"{ref['los_pairs']} / {ref['min_h_sep_m']} m" if ref else "–"
        if r.get("status") != "ok":
            rows.append(f"| {r['scenario']} | {r.get('drones', '–')} | **no**: {r.get('reason', '?')} "
                        f"| – | – | – | – | – | – | {ref_s} |")
            continue
        c, los, ms, mi = r["crashes"], r["los"], r["min_separation"], r["missions"]
        rows.append(
            f"| {r['scenario']} | {r['drones']} | yes | {c.get('midair_events', c['midair_pairs'])} / "
            f"{c['midair_vehicles']} "
            f"| {c['building']} | {los['pairs']} ({los['pairs_unintended']}) "
            f"| {_fmt(ms['horizontal_m'], ' m')} | {_fmt(ms['3d_m'], ' m')} "
            f"| {mi['finished']}/{mi['total']} | {ref_s} |")
    return head + "\n".join(rows) + "\n"


def alerts_table(runs: list[dict]) -> str:
    rows = [r for r in runs if r.get("status") == "ok" and r.get("alerts")]
    if not rows:
        return ""
    out = ("| Scenario | Events | Predicted | ≥ 10 s ahead | Min / median lead | Alerts | "
           "False alarms |\n|---|---|---|---|---|---|---|\n")
    for r in rows:
        a = r["alerts"]
        out += (f"| {r['scenario']} | {a['events']} | {a['predicted']} | {a['predicted_ge_10s']} "
                f"| {_fmt(a['lead_min_s'], ' s')} / {_fmt(a['lead_median_s'], ' s')} "
                f"| {a['alerts']} | {a['false_alarms']} |\n")
    return out
