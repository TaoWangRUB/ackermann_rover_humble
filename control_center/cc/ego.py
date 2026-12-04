"""The rover's motion state (EgoState, rover/health/ego) and the costmap
around it (EgoCostmap, rover/health/ego_costmap) as the page reads them.

rover_monitor's ego_probe sends the motion state five times a second while
the rover is commanded, moves or navigates, once a second otherwise; the
costmap once a second while active, every few seconds otherwise, and only
when Nav2 changed it. The page draws both in the Ego view card
(ui/src/ego.js).

The JSON is built here instead of with MessageToDict: proto3 JSON leaves out
every false, zero and empty field, which the page would have to guess back,
and prints each float with up to 17 digits, which would make a 300-point plan
several times larger than it needs to be on a phone over the tailnet.
Positions keep millimetres, angles a thousandth of a radian, the outline a
tenth of a millimetre.

The costmap's cells stay as the rover sent them: zlib-compressed, one class
per cell, here as base64 (a third larger than the bytes, still about 1-3 KB
for the 25,600 cells of the local costmap). The page inflates them with
DecompressionStream("deflate").
"""
import base64
from typing import Any

EGO_TOPIC = "rover/health/ego"
EGO_COSTMAP_TOPIC = "rover/health/ego_costmap"


def _metres(value: float) -> float:
    return round(float(value), 3)


def _fine(value: float) -> float:
    # The outline is small (a 0.0385 m wheel radius) and sent once per message.
    return round(float(value), 4)


def _path(path: Any) -> dict:
    return {
        "status": path.status or "none",
        "ageMs": path.age_ms,
        "frameId": path.frame_id,
        "x": [_metres(v) for v in path.x],
        "y": [_metres(v) for v in path.y],
    }


def _geometry(ego: Any) -> dict | None:
    if not ego.HasField("geometry"):
        return None
    geometry = ego.geometry
    return {
        "robotName": geometry.robot_name,
        "wheels": [
            {
                "x": _fine(w.x),
                "y": _fine(w.y),
                "radius": _fine(w.radius),
                "width": _fine(w.width),
                "steerable": w.steerable,
            }
            for w in geometry.wheels
        ],
        "body": {
            "minX": _fine(geometry.body_min_x),
            "maxX": _fine(geometry.body_max_x),
            "minY": _fine(geometry.body_min_y),
            "maxY": _fine(geometry.body_max_y),
        } if geometry.has_body else None,
        "wheelbaseM": _fine(geometry.wheelbase_m),
        "maxSteerRad": _fine(geometry.max_steer_rad),
    }


def ego_to_dict(ego: Any) -> dict:
    """An EgoState protobuf as the JSON the page receives on /ws/ego."""
    return {
        "seq": ego.seq,
        "timestamp": ego.timestamp,
        "baseFrame": ego.base_frame,
        "cmd": {
            "valid": ego.cmd_valid,
            "vx": _metres(ego.cmd_vx),
            "wz": _metres(ego.cmd_wz),
            "ageMs": ego.cmd_age_ms,
            "topic": ego.cmd_topic,
        },
        "odom": {
            "valid": ego.odom_valid,
            "vx": _metres(ego.odom_vx),
            "vy": _metres(ego.odom_vy),
            "wz": _metres(ego.odom_wz),
            "ageMs": ego.odom_age_ms,
            "topic": ego.odom_topic,
        },
        "map": {
            "valid": ego.map_valid,
            "x": _metres(ego.map_x),
            "y": _metres(ego.map_y),
            "yaw": _metres(ego.map_yaw),
        },
        "globalPlan": _path(ego.global_plan),
        "localPlan": _path(ego.local_plan),
        "goal": {
            "valid": ego.goal_valid,
            "x": _metres(ego.goal_x),
            "y": _metres(ego.goal_y),
            "yaw": _metres(ego.goal_yaw),
        },
        "geometry": _geometry(ego),
        # base_link in the costmap's frame, to place the latest costmap under
        # the rover. frame is "" while the rover has no costmap.
        "costmapPose": {
            "valid": ego.costmap_pose_valid,
            "frame": ego.costmap_frame,
            "x": _metres(ego.costmap_x),
            "y": _metres(ego.costmap_y),
            "yaw": _metres(ego.costmap_yaw),
        },
        # base_link in the odometry frame: continuous, so the page keeps the
        # driven trail in it and can draw its view in it.
        "odomPose": {
            "valid": ego.odom_pose_valid,
            "frame": ego.odom_frame,
            "x": _metres(ego.odom_pose_x),
            "y": _metres(ego.odom_pose_y),
            "yaw": _metres(ego.odom_pose_yaw),
        },
    }


def costmap_to_dict(costmap: Any) -> dict:
    """An EgoCostmap protobuf as the JSON the page receives on /ws/ego_costmap."""
    return {
        "seq": costmap.seq,
        "timestamp": costmap.timestamp,
        "sourceTopic": costmap.source_topic,
        "frameId": costmap.frame_id,
        "resolution": _fine(costmap.resolution),
        "width": costmap.width,
        "height": costmap.height,
        "origin": {
            "x": _metres(costmap.origin_x),
            "y": _metres(costmap.origin_y),
            "yaw": _metres(costmap.origin_yaw),
        },
        "ageMs": costmap.age_ms,
        "encoding": costmap.encoding,
        "cells": base64.b64encode(costmap.cells).decode("ascii"),
    }
