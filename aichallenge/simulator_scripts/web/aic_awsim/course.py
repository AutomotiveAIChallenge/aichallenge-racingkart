"""Read course.xml files without requiring bundled course assets."""
from pathlib import Path
import xml.etree.ElementTree as ET
from collections import namedtuple

Course = namedtuple("Course", "name closed centerline left_boundary right_boundary")


def load_course(path):
    root = ET.parse(Path(path)).getroot()
    center = root.find("centerline")
    if center is None:
        raise ValueError("course.xml is missing centerline")
    def points(key):
        section = root.find(key)
        return tuple((float(p.get("x")), float(p.get("y"))) for p in section.findall("point")) if section is not None else ()
    return Course(root.get("name"), center.get("closed", "false").lower() == "true",
                  points("centerline"), points("left_boundary"), points("right_boundary"))
