"""Geometry tests for worlds/office_room.sdf (run: python3 -m pytest rosmaster_r2_sim/test)."""
import os
import sys
import xml.etree.ElementTree as ET

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
from world_boxes import load_boxes  # noqa: E402

SDF = os.path.join(os.path.dirname(__file__), '..', 'worlds', 'office_room.sdf')
MODELS = ['wall_north', 'wall_south', 'wall_west_a', 'wall_west_b', 'wall_east', 'door_blocker',
          'sofa', 'table_left', 'table_right', 'chair_left', 'chair_right']
WALLS = ['wall_north', 'wall_south', 'wall_west_a', 'wall_west_b', 'wall_east']
A = 1e-3


@pytest.fixture(scope='module')
def boxes():
    return load_boxes(SDF)


def of(boxes, model):
    return [b for b in boxes if b.model == model]


def centre(b):
    return (b.x0 + b.x1) / 2, (b.y0 + b.y1) / 2


def split_furniture(boxes, model):
    """The box that reaches highest is the top or seat; the rest are legs."""
    parts = sorted(of(boxes, model), key=lambda b: b.z1)
    return parts[-1], parts[:-1]


def test_models_present(boxes):
    assert {b.model for b in boxes} == set(MODELS)


def test_sofa(boxes):
    (sofa,) = of(boxes, 'sofa')
    assert (sofa.x0, sofa.x1, sofa.y0, sofa.y1, sofa.z0, sofa.z1) == pytest.approx(
        (-0.75, 0.75, 0.70, 1.40, 0.0, 0.8), abs=A)


@pytest.mark.parametrize('model, cx', [('table_left', -1.75), ('table_right', 1.75)])
def test_tables(boxes, model, cx):
    top, legs = split_furniture(boxes, model)
    assert top.x1 - top.x0 == pytest.approx(1.4, abs=A) and top.y1 - top.y0 == pytest.approx(0.7, abs=A)
    assert top.z1 == pytest.approx(0.75, abs=A)
    assert centre(top) == pytest.approx((cx, -0.45), abs=A)
    assert len(legs) == 4
    inset = 0.05 + 0.025
    expected = {(round(cx + sx * (0.7 - inset), 3), round(-0.45 + sy * (0.35 - inset), 3))
                for sx in (-1, 1) for sy in (-1, 1)}
    assert {tuple(round(v, 3) for v in centre(leg)) for leg in legs} == expected
    for leg in legs:
        assert leg.x1 - leg.x0 == pytest.approx(0.05, abs=A) and leg.y1 - leg.y0 == pytest.approx(0.05, abs=A)


@pytest.mark.parametrize('model, cx', [('chair_left', -1.75), ('chair_right', 1.75)])
def test_chairs(boxes, model, cx):
    parts = of(boxes, model)
    legs = [b for b in parts if b.x1 - b.x0 < 0.1]
    seat = [b for b in parts if b.x1 - b.x0 >= 0.3 and b.z0 < 0.45][0]
    assert seat.z1 == pytest.approx(0.45, abs=A)
    assert centre(seat) == pytest.approx((cx, -1.20), abs=A)
    assert seat.x1 - seat.x0 == pytest.approx(0.35, abs=A) and seat.y1 - seat.y0 == pytest.approx(0.35, abs=A)
    assert len(legs) == 4
    for leg in legs:
        assert leg.x1 - leg.x0 == pytest.approx(0.03, abs=A) and leg.y1 - leg.y0 == pytest.approx(0.03, abs=A)


def test_room_inner_faces(boxes):
    assert of(boxes, 'wall_north')[0].y0 == pytest.approx(1.5, abs=A)
    assert of(boxes, 'wall_south')[0].y1 == pytest.approx(-1.5, abs=A)
    assert of(boxes, 'wall_east')[0].x0 == pytest.approx(2.5, abs=A)
    for name in ('wall_west_a', 'wall_west_b'):
        assert of(boxes, name)[0].x1 == pytest.approx(-2.5, abs=A)
    for name in WALLS:
        (wall,) = of(boxes, name)
        assert wall.z1 == pytest.approx(1.0, abs=A)
        assert min(wall.x1 - wall.x0, wall.y1 - wall.y0) == pytest.approx(0.1, abs=A)


def test_doorway_is_open(boxes):
    for b in boxes:
        if b.model in WALLS and b.x0 <= -2.5 <= b.x1:
            assert b.y1 <= 0.40 + A or b.y0 >= 1.30 - A, b
    blocker = min(of(boxes, 'door_blocker'), key=lambda b: b.x0)
    assert blocker.x1 < -2.6
    assert blocker.y0 <= 0.40 and blocker.y1 >= 1.30


def test_legs_reach_lidar_height(boxes):
    for model in ('table_left', 'table_right', 'chair_left', 'chair_right'):
        for leg in (b for b in of(boxes, model) if b.x1 - b.x0 < 0.1):
            assert leg.z0 <= 0.13 and leg.z1 >= 0.20, leg


def overlaps(a, b):
    return a.x0 < b.x1 - A and b.x0 < a.x1 - A and a.y0 < b.y1 - A and b.y0 < a.y1 - A


def test_no_overlaps(boxes):
    for i, a in enumerate(boxes):
        for b in boxes[i + 1:]:
            if a.model == b.model or (a.model in WALLS and b.model in WALLS):
                continue
            assert not overlaps(a, b), (a, b)


def test_spawn_clear(boxes):
    for b in boxes:
        dx = max(b.x0, min(0.0, b.x1))
        dy = max(b.y0, min(0.0, b.y1))
        assert (dx ** 2 + dy ** 2) ** 0.5 > 0.4, b


def test_all_static():
    for model in ET.parse(SDF).getroot().iter('model'):
        assert model.findtext('static') == 'true', model.get('name')


def test_room_is_closed(boxes):
    """Flood-fill the floor at lidar height on a 2 cm grid from the spawn point: no gap,
    for the robot or a lidar beam, may lead out of the room and its door pocket."""
    cell, lo, n = 0.02, -4.0, 400                     # covers x, y in [-4, 4)
    h = 0.13
    solid = [[False] * n for _ in range(n)]
    for b in boxes:
        if b.z0 <= h <= b.z1:
            for i in range(max(0, int((b.x0 - lo) / cell)), min(n, int((b.x1 - lo) / cell) + 1)):
                for j in range(max(0, int((b.y0 - lo) / cell)), min(n, int((b.y1 - lo) / cell) + 1)):
                    solid[i][j] = True
    start = (int(-lo / cell), int(-lo / cell))
    seen, todo = {start}, [start]
    while todo:
        i, j = todo.pop()
        x, y = lo + i * cell, lo + j * cell
        assert -3.2 < x < 2.7 and -1.7 < y < 1.7, f'free floor leads out of the room at ({x:.2f}, {y:.2f})'
        for nb in ((i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1)):
            if nb not in seen and not solid[nb[0]][nb[1]]:
                seen.add(nb)
                todo.append(nb)


def test_rejects_yaw(tmp_path):
    bad = tmp_path / 'bad.sdf'
    bad.write_text('<sdf version="1.8"><world name="w"><model name="m"><static>true</static>'
                   '<pose>0 0 0 0 0 0.5</pose><link name="l"><collision name="c"><geometry>'
                   '<box><size>1 1 1</size></box></geometry></collision></link></model></world></sdf>')
    with pytest.raises(ValueError):
        load_boxes(str(bad))
