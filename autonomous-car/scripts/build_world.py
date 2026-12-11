#!/usr/bin/env python3
"""Build a Gazebo scene for one reproducible trial."""
import argparse
from math import atan2, cos, hypot, sin, sqrt
from pathlib import Path
from xml.etree import ElementTree as ET

from mission_track import (
    JUNCTION_X, OBSTACLE_BOX_SIZE, RIGHT_LANE_Y, ROAD_WIDTH, SMALL_OBSTACLE_XY,
    START_X, STOP_LINE_X, STOP_XY, WALL_DISTANCE, branch, branch_yaw, finish_box,
)

SCENARIOS = ("baseline", "gps", "stop", "obstacle", "blocked", "mission", "marking")


def add_box(link, name, size, pose, color=None):
    item = ET.SubElement(link, "visual" if color else "collision", name=name)
    ET.SubElement(item, "pose").text = pose
    ET.SubElement(ET.SubElement(ET.SubElement(item, "geometry"), "box"), "size").text = size
    if color:
        material = ET.SubElement(item, "material")
        for channel in ("ambient", "diffuse", "emissive"):
            ET.SubElement(material, channel).text = color


def add_stop(world, x, lateral):
    model = ET.SubElement(world, "model", name="stop_sign")
    ET.SubElement(model, "static").text = "true"
    ET.SubElement(model, "pose").text = f"{x} {lateral} 0 0 0 0"
    link = ET.SubElement(model, "link", name="sign")
    add_box(link, "post", "0.035 0.035 1.0", "0 0 0.5 0 0 0", "0.35 0.35 0.35 1")
    # Horizontal strips approximate the straight edges of two concentric octagons.
    for name, half_width, x, color in (
        ("rim", 0.29, 0.0, "0.9 0.9 0.9 1"),
        ("face", 0.264, -0.012, "0.65 0.015 0.018 1"),
    ):
        strip = 2.0 * half_width / 41
        for index in range(41):
            z = (index - 20) * strip
            width = 2 * min(half_width, sqrt(2) * half_width - abs(z))
            add_box(link, f"{name}_{index}", f"0.011 {width} {strip + 0.0001}",
                    f"{x} 0 {0.79 + z} 0 0 0", color)
    letters = (
        ("111", "100", "111", "001", "111"),
        ("111", "010", "010", "010", "010"),
        ("111", "101", "101", "101", "111"),
        ("111", "101", "111", "100", "100"),
    )
    for letter, rows in enumerate(letters):
        for row, pixels in enumerate(rows):
            for col, pixel in enumerate(pixels):
                if pixel == "1":
                    y = (7 - letter * 4 - col) * 0.021
                    z = 0.79 + (2 - row) * 0.021
                    add_box(link, f"text_{letter}_{row}_{col}", "0.006 0.022 0.022",
                            f"-0.021 {y:.3f} {z:.3f} 0 0 0", "0.95 0.95 0.95 1")


def add_barrier(world, name, xy, size, color, yaw=0.0):
    model = ET.SubElement(world, "model", name=name)
    ET.SubElement(model, "static").text = "true"
    x, y = xy
    ET.SubElement(model, "pose").text = f"{START_X + x} {y} {size[2] / 2} 0 0 {yaw}"
    link = ET.SubElement(model, "link", name="body")
    dims = " ".join(map(str, size))
    add_box(link, "collision", dims, "0 0 0 0 0 0")
    add_box(link, "body", dims, "0 0 0 0 0 0", color)


def add_mission(world, obstacle_x, sign):
    car_pose = world.find("./model[@name='project_car']/pose")
    car_pose.text = f"{START_X} {RIGHT_LANE_Y} 0.325 0 0 0"
    for name in ("road", "obstacle", "route_markers"):
        world.remove(world.find(f"./model[@name='{name}']"))

    model = ET.SubElement(world, "model", name="road")
    ET.SubElement(model, "static").text = "true"
    link = ET.SubElement(model, "link", name="surface")
    segments = (
        ((-4.0, 0.0), (JUNCTION_X, 0.0)),
        (branch("right", WALL_DISTANCE + 2), branch("left", WALL_DISTANCE + 2)),
    )
    for i, ((x0, y0), (x1, y1)) in enumerate(segments):
        yaw = atan2(y1 - y0, x1 - x0)
        length = hypot(x1 - x0, y1 - y0)
        x, y = START_X + (x0 + x1) / 2, (y0 + y1) / 2
        height = 0.015 + i * 0.0004
        add_box(link, f"asphalt_{i}", f"{length + 0.42} {ROAD_WIDTH} 0.025",
                f"{x} {y} {height} 0 0 {yaw}", "0.12 0.14 0.17 1")
        for side in (-1, 1):
            offset = side * (ROAD_WIDTH / 2 - 0.12)
            # Leave the incoming lane open on the near edge of the cross street.
            edge_sections = (
                ((-length / 2, -ROAD_WIDTH / 2), (ROAD_WIDTH / 2, length / 2))
                if i == 1 and side == 1 else
                ((-length / 2, length / 2 - ROAD_WIDTH / 2),)
                if i == 0 else ((-length / 2, length / 2),)
            )
            for section, (start, end) in enumerate(edge_sections):
                along = (start + end) / 2
                edge_x = x + along * cos(yaw) - offset * sin(yaw)
                edge_y = y + along * sin(yaw) + offset * cos(yaw)
                add_box(link, f"edge_{i}_{side}_{section}", f"{end - start} 0.07 0.005",
                        f"{edge_x} {edge_y} 0.04 0 0 {yaw}", "0.75 0.75 0.75 1")
        for mark in range(max(1, round(length / 2.5))):
            offset = length * ((mark + 0.5) / max(1, round(length / 2.5)) - 0.5)
            if i == 1 and offset > ROAD_WIDTH / 2:
                continue
            add_box(link, f"dash_{i}_{mark}", "0.65 0.08 0.005",
                    f"{x + offset * cos(yaw)} {y + offset * sin(yaw)} 0.04 0 0 {yaw}",
                    "0.85 0.69 0.24 1")
    solid_start = ROAD_WIDTH / 2 + 0.25
    solid_end = WALL_DISTANCE + 1.6
    add_box(link, "left_branch_solid_centerline", f"{solid_end - solid_start} 0.12 0.005",
            f"{START_X + JUNCTION_X} {(solid_start + solid_end) / 2} 0.041 0 0 {branch_yaw('left')}",
            "0.85 0.69 0.24 1")
    add_box(link, "stop_line", f"0.14 {ROAD_WIDTH / 2 - 0.2} 0.006",
            f"{START_X + STOP_LINE_X} {RIGHT_LANE_Y} 0.041 0 0 0", "0.87 0.87 0.87 1")
    if sign == "present":
        add_stop(world, START_X + STOP_XY[0], STOP_XY[1])
    elif sign == "decoy":
        add_stop(world, START_X + 29, 4.02)
    box_color = "0.36 0.20 0.08 1"
    add_barrier(world, "small_obstacle", (obstacle_x, SMALL_OBSTACLE_XY[1]),
                OBSTACLE_BOX_SIZE, box_color)
    add_barrier(world, "left_branch_lane_obstacle", finish_box("left")[:2],
                OBSTACLE_BOX_SIZE, box_color, branch_yaw("left"))
    add_barrier(world, "end_barrier_right", branch("right", WALL_DISTANCE),
                (0.65, ROAD_WIDTH + 0.5, 1.15), "0.36 0.18 0.10 1", branch_yaw("right"))


def comparison_world(world, marking, passing):
    road = world.find("./model[@name='road']/link")
    for dash in list(road.findall("visual")):
        if dash.get("name", "").startswith("dash_0_") and marking != "dashed":
            road.remove(dash)
    if marking == "solid":
        add_box(road, "comparison_solid", "32 0.12 0.005",
                f"{START_X + 14} 0 0.041 0 0 0", "0.85 0.69 0.24 1")
    if passing == "blocked":
        add_barrier(world, "passing_lane_obstacle", (13, -RIGHT_LANE_Y),
                    (1.30, 1.26, 1.12), "0.36 0.20 0.08 1")


def build(scenario, output, obstacle_x=SMALL_OBSTACLE_XY[0], marking="solid", passing="free", sign="present"):
    root = ET.parse(Path(__file__).resolve().parents[1] / "worlds/drive_test.sdf")
    world = root.getroot().find("world")
    origin = ET.SubElement(world, "spherical_coordinates")
    for key, val in (
        ("surface_model", "EARTH_WGS84"), ("world_frame_orientation", "ENU"),
        ("latitude_deg", "31.5"), ("longitude_deg", "35.0"),
        ("elevation", "0"), ("heading_deg", "0"),
    ):
        ET.SubElement(origin, key).text = val
    ET.SubElement(world, "plugin", filename="ignition-gazebo-navsat-system",
                  name="ignition::gazebo::systems::NavSat")
    link = next(
        link for link in world.findall("./model[@name='project_car']/link")
        if link.find("sensor") is not None
    )
    # The body link is offset from the vehicle frame by (-0.151427, 0, 0.175).
    navsat = ET.SubElement(link, "sensor", name="gps", type="navsat")
    ET.SubElement(navsat, "pose").text = "0.151427 0 0 0 0 0"
    ET.SubElement(navsat, "topic").text = "/car/gps"
    ET.SubElement(navsat, "update_rate").text = "20"
    link.append(ET.fromstring("""
      <sensor name="front_lidar" type="gpu_lidar">
        <pose>1.04 0 0.24 0 0 0</pose>
        <topic>/car/scan</topic><update_rate>15</update_rate>
        <lidar><scan><horizontal><samples>361</samples><resolution>1</resolution>
          <min_angle>-1.5708</min_angle><max_angle>1.5708</max_angle>
        </horizontal></scan><range><min>0.10</min><max>18</max><resolution>0.01</resolution></range></lidar>
      </sensor>"""))
    obstacle = world.find("./model[@name='obstacle']")
    if scenario in ("mission", "marking"):
        add_mission(world, obstacle_x, sign)
        if scenario == "marking":
            comparison_world(world, marking, passing)
    elif scenario in ("obstacle", "blocked"):
        world.find("./model[@name='road']/link/visual/geometry/box/size").text = "18 6.4 0.025"
        obstacle.find("pose").text = "-4.0 0 0.42 0 0 0"
        size = "0.60 6.4 0.84" if scenario == "blocked" else "0.60 0.54 0.84"
        for element in obstacle.findall(".//size"):
            element.text = size
        world.remove(world.find("./model[@name='route_markers']"))
    if scenario == "stop":
        add_stop(world, -5.7, -0.95)
    ET.indent(root, space="  ")
    root.write(output, encoding="utf-8", xml_declaration=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scenario", choices=SCENARIOS)
    parser.add_argument("output", type=Path)
    parser.add_argument("--obstacle-x", type=float, choices=(11, 13, 15), default=13)
    parser.add_argument("--marking", choices=("solid", "dashed", "unknown"), default="solid")
    parser.add_argument("--passing", choices=("free", "blocked"), default="free")
    parser.add_argument("--sign", choices=("present", "absent", "decoy"), default="present")
    args = parser.parse_args()
    build(args.scenario, args.output, args.obstacle_x, args.marking, args.passing, args.sign)
