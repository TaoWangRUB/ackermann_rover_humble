"""Boxes on the course (OpenSCENARIO MiscObject, category obstacle): their Gazebo model.

Pure: the SDF the runner sends to the world's create service. The box stands on the floor
(z = 0) with its footprint centred on the entity's position; it is static (it does not move
when the rover touches it) and has a collision and a visual, so the physics, the depth
camera and therefore /scan and the costmaps see it. A box with static: false is a light
box of its mass_kg (a solid box's inertia) that the rover can push.

A static box moved by the world's set_pose service (move_entity) takes its collision along:
in this Gazebo (gz-sim 8.11, checked in an isolated server) a body dropped over the moved box
lands on it, one dropped over its old place falls to the floor.
"""

from typing import Tuple

from course_map.lane_deviation import compose

from .scenario import Entity

# A colour that stands out against the hall's floor and walls in a camera image.
BOX_RGBA = (0.85, 0.35, 0.10, 1.0)


def world_pose(entity: Entity, course_in_world: Tuple[float, float, float]) -> Tuple[float, float, float]:
    """The box's pose in the Gazebo world: its course pose placed through the course's
    sim.world_pose (the course frame's pose in the world)."""
    return compose(course_in_world, (entity.pose.x, entity.pose.y, entity.pose.yaw))


def box_sdf(entity: Entity, course_in_world: Tuple[float, float, float]) -> str:
    """SDF of the box model, posed in the Gazebo world."""
    x, y, yaw = world_pose(entity, course_in_world)
    lx, ly, lz = entity.length_m, entity.width_m, entity.height_m
    rgba = ' '.join(f'{v:g}' for v in BOX_RGBA)
    inertial = ''
    if not entity.static:
        m = entity.mass_kg
        ixx, iyy, izz = m * (ly * ly + lz * lz) / 12.0, m * (lx * lx + lz * lz) / 12.0, m * (lx * lx + ly * ly) / 12.0
        inertial = (f'      <inertial><pose>0 0 {lz / 2.0:.4f} 0 0 0</pose><mass>{m:g}</mass><inertia>'
                    f'<ixx>{ixx:.6g}</ixx><iyy>{iyy:.6g}</iyy><izz>{izz:.6g}</izz></inertia></inertial>\n')
    geometry = f'<geometry><box><size>{lx:.4f} {ly:.4f} {lz:.4f}</size></box></geometry>'
    # The link's origin is on the floor; the box's centre is half its height above it.
    inner = f'<pose>0 0 {lz / 2.0:.4f} 0 0 0</pose>'
    return (
        '<?xml version="1.0"?>\n'
        '<sdf version="1.9">\n'
        f'  <model name="{entity.model_name}">\n'
        f'    <static>{"true" if entity.static else "false"}</static>\n'
        f'    <pose>{x:.4f} {y:.4f} 0 0 0 {yaw:.6f}</pose>\n'
        '    <link name="link">\n'
        f'{inertial}'
        f'      <collision name="collision">{inner}{geometry}</collision>\n'
        f'      <visual name="visual">{inner}{geometry}\n'
        f'        <material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material>\n'
        '      </visual>\n'
        '    </link>\n'
        '  </model>\n'
        '</sdf>\n')


def footprint(entity: Entity):
    """(x, y, yaw, length, width) of the box's footprint in the course frame."""
    return entity.pose.x, entity.pose.y, entity.pose.yaw, entity.length_m, entity.width_m
