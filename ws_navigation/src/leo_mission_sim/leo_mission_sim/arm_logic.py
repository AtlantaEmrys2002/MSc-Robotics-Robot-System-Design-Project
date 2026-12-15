"""Fake manipulator rules for the simulation (no ROS).

SIMULATION ONLY: stands in for the arm (Mitesha's /manipulate_object server) so the mission
can run end to end in Gazebo. It does not move joints; it checks what a real arm would need
and then moves the block in Gazebo:

  pick   succeeds if a block (not carried, not delivered) is within `reach` of the arm
         base; the block is then "carried" (moved out of sight).
  place  succeeds if the robot carries a block and a bin is within `reach` of the arm
         base; the block is put into that bin. A bin of another colour fails, like the
         mock world, so a colour mix-up is visible (RQ2.3).

Positions are in the Gazebo world frame = map frame (the robot spawns at the origin).
"""
from dataclasses import dataclass, field
from math import cos, hypot, sin


@dataclass
class SimObject:
    """A block or bin in the arena."""

    name: str
    colour: str
    x: float
    y: float


@dataclass
class ArmWorld:
    """Where the blocks and bins are, and which block is carried."""

    blocks: dict                       # name -> SimObject
    bins: dict                         # name -> SimObject
    arm_base_x: float = 0.15           # arm base ahead of base_footprint [m]
    reach: float = 0.25                # RQ1.2.1 / RQ1.3.1
    tolerance: float = 0.08            # extra margin for the simulated arm
    carried: str = ''                  # name of the carried block
    delivered: dict = field(default_factory=dict)   # block name -> bin name

    @classmethod
    def from_layout(cls, layout, **kwargs):
        """Build from a layout dict (config/layout.yaml)."""
        blocks = {'block_' + c: SimObject('block_' + c, c, x, y)
                  for c, (x, y) in layout['blocks'].items()}
        bins = {'bin_' + c: SimObject('bin_' + c, c, x, y)
                for c, (x, y) in layout['bins'].items()}
        return cls(blocks, bins, **kwargs)

    def arm_base(self, robot):
        """Arm base position for a robot pose (x, y, yaw)."""
        x, y, yaw = robot
        return x + self.arm_base_x * cos(yaw), y + self.arm_base_x * sin(yaw)

    def nearest(self, objects, robot):
        """(object, distance from the arm base) of the nearest object, or (None, inf)."""
        ax, ay = self.arm_base(robot)
        best, dist = None, float('inf')
        for obj in objects:
            d = hypot(obj.x - ax, obj.y - ay)
            if d < dist:
                best, dist = obj, d
        return best, dist

    def beyond(self, dist):
        """Note for the result message when `dist` is over the real reach (inside the
        simulation tolerance): the real arm would not get there."""
        over = dist - self.reach
        return '' if over <= 0 else (' BEYOND REAL REACH by %.0f mm' % (over * 1000))

    def pick(self, robot):
        """Try to pick. Returns (success, holding, message, block or None)."""
        if self.carried:
            return False, True, 'already holding ' + self.carried, None
        free = [b for b in self.blocks.values() if b.name not in self.delivered]
        obj, dist = self.nearest(free, robot)
        if obj is None or dist > self.reach + self.tolerance:
            return False, False, ('no block within reach (nearest %.2f m from the arm base)'
                                  % dist), None
        self.carried = obj.name
        return True, True, 'picked %s (%.2f m from the arm base)%s' % (
            obj.name, dist, self.beyond(dist)), obj

    def place(self, robot):
        """Try to place. Returns (success, holding, message, (block, bin) or None)."""
        if not self.carried:
            return False, False, 'not holding a block', None
        target, dist = self.nearest(self.bins.values(), robot)
        if target is None or dist > self.reach + self.tolerance:
            return False, True, ('no bin within reach (nearest %.2f m from the arm base)'
                                 % dist), None
        block = self.blocks[self.carried]
        if target.colour != block.colour:
            return False, True, 'WRONG BIN: %s block at the %s bin' % (
                block.colour, target.colour), None
        self.carried = ''
        self.delivered[block.name] = target.name
        return True, False, 'placed %s in %s (%.2f m from the arm base)%s' % (
            block.name, target.name, dist, self.beyond(dist)), (block, target)
