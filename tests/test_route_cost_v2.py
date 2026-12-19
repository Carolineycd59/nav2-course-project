"""Standalone tests for M7 v2 static-map route cost (run separately)."""
import math
import os
import sys
import tempfile
from pathlib import Path

import yaml
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src/njnu_nav2_course_project"))

from njnu_nav2_course_project.student_extensions import personalize_route
from njnu_nav2_course_project import route_cost
from njnu_nav2_course_project.waypoint_loader import Waypoint


def make_map(tmp, name="m", size=(40, 20), wall_x=None, full_wall=False, origin=(-2.0, -2.0)):
    w, h = size
    img = Image.new("L", (w, h), 254)  # free
    px = img.load()
    if wall_x is not None:
        for r in range(h if full_wall else int(h * 0.75)):
            px[wall_x, r] = 0
    p = Path(tmp) / f"{name}.pgm"
    img.save(p)
    y = Path(tmp) / f"{name}.yaml"
    y.write_text(yaml.safe_dump({"image": p.name, "resolution": 0.1, "origin": [origin[0], origin[1], 0.0],
                                 "negate": 0, "occupied_thresh": 0.65, "free_thresh": 0.196}), encoding="utf-8")
    return str(y)


def test_empty_and_inputs_not_mutated():
    home = Waypoint("HOME", 0, 0, 0)
    pts = [Waypoint("A", 1, 0, 0), Waypoint("B", 1, 1, 0)]
    orig = list(pts)
    assert personalize_route(home, [], "time") == []
    personalize_route(home, pts, "time")
    assert pts == orig


def test_duplicate_coords_and_finite_output():
    with tempfile.TemporaryDirectory() as td:
        os.environ["NJNU_ROUTE_MAP"] = make_map(td)
        home = Waypoint("HOME", -1.0, -0.5, 0)
        pts = [Waypoint("A", 0.5, -0.5, 0), Waypoint("B", 0.5, -0.5, 0), Waypoint("C", 1.0, -1.0, 0)]
        old = os.environ.get("NJNU_ROUTE_MAP")
        try:
            out = personalize_route(home, pts, "time")
            assert len(out) == 3
            assert sorted(p.name for p in out) == ["A", "B", "C"]
            m = route_cost.build_cost_model(home, pts, "time")
            for row in m.costs:
                assert all(math.isfinite(v) for v in row)
        finally:
            if old is None:
                os.environ.pop("NJNU_ROUTE_MAP", None)
            else:
                os.environ["NJNU_ROUTE_MAP"] = old


def test_around_wall_and_angle_wrap():
    with tempfile.TemporaryDirectory() as td:
        os.environ["NJNU_ROUTE_MAP"] = make_map(td, wall_x=20)
        try:
            home = Waypoint("HOME", -1.0, -0.5, math.pi)
            a = Waypoint("A", 1.0, -0.5, -math.pi)
            b = Waypoint("B", 1.0, -1.5, 0.0)
            out = personalize_route(home, [a, b], "time")
            assert sorted(p.name for p in out) == ["A", "B"]
            m = route_cost.build_cost_model(home, [a, b], "time")
            # straight line would be ~2.0 m; wall forces detour
            assert m.path_lengths[0][1] > 2.05
            assert all(math.isfinite(v) for v in m.costs[0])
            # pi and -pi are the same heading; wrap must not produce a huge turn
            c1 = route_cost.build_cost_model(Waypoint("H", -1, -0.5, math.pi), [Waypoint("X", -0.5, -0.5, math.pi)], "time").costs[0][1]
            c2 = route_cost.build_cost_model(Waypoint("H", -1, -0.5, -math.pi), [Waypoint("X", -0.5, -0.5, -math.pi)], "time").costs[0][1]
            assert abs(c1 - c2) < 1e-6
        finally:
            os.environ.pop("NJNU_ROUTE_MAP", None)


def test_disconnected_falls_back_and_complete_permutation():
    with tempfile.TemporaryDirectory() as td:
        os.environ["NJNU_ROUTE_MAP"] = make_map(td, wall_x=20, full_wall=True)
        try:
            home = Waypoint("HOME", -1.0, -0.5, 0)
            pts = [Waypoint("A", 1.0, -0.5, 0), Waypoint("B", 1.0, -1.0, 0), Waypoint("C", 0.5, -1.5, 0)]
            out = personalize_route(home, pts, "time")
            assert len(out) == 3
            assert sorted(p.name for p in out) == ["A", "B", "C"]
            try:
                route_cost.build_cost_model(home, pts, "time")
            except route_cost.RouteCostError:
                pass
            else:
                raise AssertionError("disconnected map must raise RouteCostError")
        finally:
            os.environ.pop("NJNU_ROUTE_MAP", None)


def test_stability_and_negative_coords():
    with tempfile.TemporaryDirectory() as td:
        os.environ["NJNU_ROUTE_MAP"] = make_map(td, wall_x=20, origin=(-2.0, -2.0))
        try:
            home = Waypoint("HOME", -1.5, -1.5, 0)
            pts = [Waypoint("A", -0.5, -1.5, 0), Waypoint("B", 1.0, -0.5, 0), Waypoint("C", 1.0, -1.5, 0)]
            r1 = [p.name for p in personalize_route(home, pts, "time")]
            r2 = [p.name for p in personalize_route(home, pts, "time")]
            assert r1 == r2
            assert sorted(r1) == ["A", "B", "C"]
        finally:
            os.environ.pop("NJNU_ROUTE_MAP", None)


if __name__ == "__main__":
    failed = 0
    for name in sorted(n for n in list(globals()) if n.startswith("test_")):
        try:
            globals()[name]()
            print("PASS", name)
        except Exception as exc:
            failed += 1
            print("FAIL", name, exc)
            raise
    raise SystemExit(failed)
