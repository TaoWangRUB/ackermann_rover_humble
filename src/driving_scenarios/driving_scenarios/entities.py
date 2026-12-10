"""Boxes on the course (OpenSCENARIO MiscObject, category obstacle): their Gazebo model.

Pure: the SDF the runner sends to the world's create service. The box stands on the floor
(z = 0) with its footprint centred on the entity's position; it is static (it does not move
when the rover touches it) and has a collision and a visual, so the physics, the depth
camera and therefore /scan and the costmaps see it.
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
    geometry = f'<geometry><box><size>{lx:.4f} {ly:.4f} {lz:.4f}</size></box></geometry>'
    # The link's origin is on the floor; the box's centre is half its height above it.
    inner = f'<pose>0 0 {lz / 2.0:.4f} 0 0 0</pose>'
    return (
        '<?xml version="1.0"?>\n'
        '<sdf version="1.9">\n'
        f'  <model name="{entity.model_name}">\n'
        '    <static>true</static>\n'
        f'    <pose>{x:.4f} {y:.4f} 0 0 0 {yaw:.6f}</pose>\n'
        '    <link name="link">\n'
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
