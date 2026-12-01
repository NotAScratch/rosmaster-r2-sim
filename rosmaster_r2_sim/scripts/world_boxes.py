"""Read the box shapes out of an SDF world, as axis-aligned boxes in world coordinates.

Used by the office_room tests and office_room_check.py to know where the walls and
furniture are. Only handles worlds with no rotation (every pose's roll, pitch and yaw
must be 0), which keeps every box axis-aligned.
"""
import xml.etree.ElementTree as ET
from typing import NamedTuple


class Box(NamedTuple):
    model: str
    x0: float
    x1: float
    y0: float
    y1: float
    z0: float
    z1: float


def _offset(element):
    """The x, y, z of an element's <pose>, or zeros. Rejects any rotation."""
    text = element.findtext('pose')
    if not text:
        return 0.0, 0.0, 0.0
    x, y, z, roll, pitch, yaw = (float(v) for v in text.split())
    if roll or pitch or yaw:
        raise ValueError(f"{element.get('name')}: rotated poses are not supported")
    return x, y, z


def load_boxes(sdf_path):
    """One Box per <collision> box in the world; other shapes (the ground plane) are skipped."""
    boxes = []
    for model in ET.parse(sdf_path).getroot().iter('model'):
        mx, my, mz = _offset(model)
        for link in model.iter('link'):
            lx, ly, lz = _offset(link)
            for collision in link.iter('collision'):
                size = collision.findtext('geometry/box/size')
                if size is None:
                    continue
                cx, cy, cz = _offset(collision)
                sx, sy, sz = (float(v) for v in size.split())
                x, y, z = mx + lx + cx, my + ly + cy, mz + lz + cz
                boxes.append(Box(model.get('name'), x - sx / 2, x + sx / 2,
                                 y - sy / 2, y + sy / 2, z - sz / 2, z + sz / 2))
    return boxes
