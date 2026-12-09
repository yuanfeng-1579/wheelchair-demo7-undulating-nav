"""TDD unit tests for undulating-road invalid-goal rejection and active goal monitoring."""

import json
import math
from pathlib import Path

import numpy as np


WORKSPACE = Path(__file__).resolve().parents[1]
FOOTPRINT = [[0.32, 0.24], [0.32, -0.24], [-0.32, -0.24], [-0.32, 0.24]]


def _corridor_costmap(width=200, height=100, resolution=0.05, origin=(0.0, -2.5)):
    """Build a 10m x 5m corridor with walls at y in [-2.15,-2.0] and [2.0,2.15]."""
    grid = np.zeros((height, width), dtype=np.int8)
    # y in [2.0, 2.15] -> rows 90..93; y in [-2.15, -2.0] -> rows 7..10
    grid[7:10, :] = 100
    grid[90:93, :] = 100
    # Inscribed band (0.24 m ~ 5 cells) inside the walls
    grid[10:15, :] = 99
    grid[85:90, :] = 99
    return grid, resolution, origin


def test_costmap_view_accepts_free_reachable_goal():
    from lidar3d_nav_adapter.goal_guard import CostmapView

    grid, res, origin = _corridor_costmap()
    view = CostmapView(grid, res, origin)
    result = view.evaluate_goal(5.0, 0.0, 0.0, FOOTPRINT, robot_xy=(1.5, 0.0), check_connectivity=True)
    assert result.valid
    assert result.reason == 'ok'
    assert result.cost == 0


def test_costmap_view_rejects_out_of_bounds_and_unknown_goal():
    from lidar3d_nav_adapter.goal_guard import CostmapView

    grid, res, origin = _corridor_costmap()
    grid[45:55, 100:110] = -1
    view = CostmapView(grid, res, origin)

    outside = view.evaluate_goal(12.0, 0.0, 0.0, FOOTPRINT, robot_xy=(1.5, 0.0))
    assert not outside.valid
    assert outside.reason == 'out_of_bounds'

    unknown = view.evaluate_goal(5.2, 0.0, 0.0, FOOTPRINT, robot_xy=(1.5, 0.0))
    assert not unknown.valid
    assert unknown.reason == 'unknown_space'


def test_costmap_view_rejects_lethal_and_inscribed_obstacle_goal():
    from lidar3d_nav_adapter.goal_guard import CostmapView

    grid, res, origin = _corridor_costmap()
    # Mark a detected 3D stone at x=4.0 (col 80), y=0.0 (row 50)
    grid[49:52, 79:82] = 100
    grid[44:57, 74:87] = np.maximum(grid[44:57, 74:87], 99)
    view = CostmapView(grid, res, origin)

    on_wall = view.evaluate_goal(3.0, 2.05, 0.0, FOOTPRINT, robot_xy=(1.5, 0.0))
    assert not on_wall.valid
    assert on_wall.reason == 'on_obstacle'
    assert on_wall.cost == 100

    on_stone_inscribed = view.evaluate_goal(3.82, 0.0, 0.0, FOOTPRINT, robot_xy=(1.5, 0.0))
    assert not on_stone_inscribed.valid
    assert on_stone_inscribed.reason == 'on_obstacle'
    assert on_stone_inscribed.cost == 99


def test_costmap_view_rejects_oriented_footprint_clipping_lethal_obstacle():
    from lidar3d_nav_adapter.goal_guard import CostmapView

    grid, res, origin = _corridor_costmap()
    # Small lethal point at (5.30, 0.0) -> col 106, row 50.
    # Goal at (5.00, 0.0) with yaw=0 has center cell cost 0, but robot front reaches x=5.32!
    grid[50, 106] = 100
    view = CostmapView(grid, res, origin)

    pointing_into = view.evaluate_goal(5.0, 0.0, 0.0, FOOTPRINT, robot_xy=(1.5, 0.0))
    assert not pointing_into.valid
    assert pointing_into.reason == 'footprint_collision'

    # Rotated 90 deg (half-width 0.24 m along +x -> reaches x=5.24 < 5.30): clears the lethal cell!
    parallel = view.evaluate_goal(5.0, 0.0, math.pi / 2.0, FOOTPRINT, robot_xy=(1.5, 0.0))
    assert parallel.valid


def test_costmap_view_rejects_unreachable_goal_behind_closed_wall():
    from lidar3d_nav_adapter.goal_guard import CostmapView

    # 10m x 7m map with a closed wall at y in [2.0, 2.15] (rows 110..113) and open space beyond y=2.15.
    grid = np.zeros((140, 200), dtype=np.int8)
    grid[110:113, :] = 100
    grid[105:110, :] = 99
    grid[113:118, :] = 99
    view = CostmapView(grid, 0.05, (0.0, -3.5))
    # y=2.80 is in free space with footprint completely inside the map, but sealed behind the closed wall!
    behind_wall = view.evaluate_goal(5.0, 2.80, 0.0, FOOTPRINT, robot_xy=(1.5, 0.0), check_connectivity=True)
    assert not behind_wall.valid
    assert behind_wall.reason == 'unreachable'


def test_costmap_view_active_monitor_skips_connectivity_and_catches_new_obstacle():
    from lidar3d_nav_adapter.goal_guard import CostmapView

    grid, res, origin = _corridor_costmap()
    # Temporary narrow pinch at x=3.0 does NOT cover the active goal at (8.0, 0.0).
    grid[15:85, 60] = 99
    view = CostmapView(grid, res, origin)
    still_valid = view.evaluate_goal(8.0, 0.0, 0.0, FOOTPRINT, check_connectivity=False)
    assert still_valid.valid

    # Once a newly seen 3D obstacle covers the active goal at (8.0, 0.0), active monitor rejects it.
    grid[49:52, 159:162] = 100
    blocked_view = CostmapView(grid, res, origin)
    now_invalid = blocked_view.evaluate_goal(8.0, 0.0, 0.0, FOOTPRINT, check_connectivity=False)
    assert not now_invalid.valid
    assert now_invalid.reason == 'on_obstacle'


def test_goal_guard_node_rejects_invalid_click_and_cancels_newly_blocked_active_goal(monkeypatch):
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import OccupancyGrid

    monkeypatch.syspath_prepend(str(WORKSPACE / 'src/lidar3d_nav_adapter/scripts'))
    from goal_guard_node import GoalGuardNode

    def make_grid_msg(arr, res=0.05, origin=(0.0, -2.5)):
        msg = OccupancyGrid()
        msg.header.frame_id = 'map'
        msg.info.resolution = res
        msg.info.width = arr.shape[1]
        msg.info.height = arr.shape[0]
        msg.info.origin.position.x = origin[0]
        msg.info.origin.position.y = origin[1]
        msg.info.origin.orientation.w = 1.0
        msg.data = arr.ravel().tolist()
        return msg

    def make_pose(x, y):
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.orientation.w = 1.0
        return msg

    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=false'])
    node = None
    try:
        node = GoalGuardNode()
        sent_goals = []
        canceled_handles = []
        statuses = []
        markers = []
        accepted_poses = []

        class FakeGoalHandle:
            def __init__(self, idx):
                self.idx = idx
                self.accepted = True

            def cancel_goal_async(self):
                canceled_handles.append(self.idx)

            def get_result_async(self):
                class FakeFuture:
                    def add_done_callback(self, cb):
                        pass
                return FakeFuture()

        class FakeSendFuture:
            def __init__(self, handle):
                self._handle = handle

            def result(self):
                return self._handle

            def add_done_callback(self, cb):
                cb(self)

        monkeypatch.setattr(node, 'lookup_robot_xy', lambda frame: (1.5, 0.0))
        monkeypatch.setattr(node, 'send_nav_goal', lambda pose: (
            sent_goals.append((pose.pose.position.x, pose.pose.position.y)) or FakeSendFuture(FakeGoalHandle(len(sent_goals)))
        ))
        monkeypatch.setattr(node.status_pub, 'publish', lambda msg: statuses.append(json.loads(msg.data)))
        monkeypatch.setattr(node.marker_pub, 'publish', lambda msg: markers.append(msg))
        monkeypatch.setattr(node.accepted_pub, 'publish', lambda msg: accepted_poses.append(msg))

        grid, res, origin = _corridor_costmap()
        node.on_costmap(make_grid_msg(grid, res, origin))

        # 1) Invalid click directly onto wall (y=2.05) must be rejected immediately without sending action.
        node.on_goal_request(make_pose(4.0, 2.05))
        assert not sent_goals
        assert not accepted_poses
        assert statuses[-1]['status'] == 'rejected'
        assert statuses[-1]['reason'] == 'on_obstacle'
        assert any(m.text and 'INVALID GOAL' in m.text for m in markers[-1].markers)

        # 2) Valid click at distant (7.85, -0.45) is accepted and forwarded.
        node.on_goal_request(make_pose(7.85, -0.45))
        assert sent_goals == [(7.85, -0.45)]
        assert len(accepted_poses) == 1
        assert statuses[-1]['status'] == 'accepted'
        assert not canceled_handles

        # 3) Mid-trip costmap update reveals a 3D pit at (7.85, -0.45) -> col 157, row 41.
        updated = grid.copy()
        updated[39:44, 155:160] = 100
        node.on_costmap(make_grid_msg(updated, res, origin))
        assert canceled_handles == [1]
        assert statuses[-1]['status'] == 'canceled_invalid'
        assert statuses[-1]['phase'] == 'active_monitor'
        assert statuses[-1]['reason'] == 'on_obstacle'
        assert any(m.text and 'INVALID GOAL' in m.text for m in markers[-1].markers)
        # Subsequent costmap updates do NOT cancel again once cleared.
        node.on_costmap(make_grid_msg(updated, res, origin))
        assert canceled_handles == [1]
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
