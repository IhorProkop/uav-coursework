import pytest

from uav_mission.core.mission_trigger import MissionTrigger
from uav_mission.core.obstacle_model import BoxObstacle, placed_obstacle
from uav_mission.core.velocity import altitude_hold_speed


def test_start_trigger_fires_immediately():
    assert MissionTrigger("at_start", 0, 0.0).update("", None, None)


def test_leg_trigger_waits_for_distance_on_the_right_leg():
    trigger = MissionTrigger("on_leg", 1, 1.0)
    assert trigger.mode == "on_leg"
    assert not trigger.update("following_path", 0, (0.0, 0.0))
    assert not trigger.update("holding_at_waypoint", 1, (0.0, 0.0))
    assert not trigger.update("following_path", 1, None)
    assert not trigger.update("following_path", 1, (2.0, 0.0))
    assert not trigger.update("following_path", 1, (2.6, 0.5))
    assert trigger.update("following_path", 1, (2.6, 0.8))


def test_hold_trigger_fires_while_holding_at_the_waypoint():
    trigger = MissionTrigger("on_hold", 0, 0.0)
    assert not trigger.update("following_path", 0, (0.0, 0.0))
    assert not trigger.update("holding_at_waypoint", 1, (0.0, 0.0))
    assert trigger.update("holding_at_waypoint", 0, None)


@pytest.mark.parametrize("mode, distance", [("sometime", 0.0), ("on_leg", -1.0)])
def test_invalid_triggers_are_rejected(mode, distance):
    with pytest.raises(ValueError):
        MissionTrigger(mode, 0, distance)


def test_world_placement_keeps_coordinates():
    box = BoxObstacle("b", 1.0, 2.0, (0.4, 0.4, 2.0))
    assert placed_obstacle(box, "world", None) is box


def test_relative_placement_offsets_from_drone():
    box = BoxObstacle("pole", 0.29, 0.0, (0.04, 0.04, 2.0))
    placed = placed_obstacle(box, "relative_to_drone", (3.8, 0.4))
    assert (placed.x, placed.y) == pytest.approx((4.09, 0.4))
    assert placed.size == box.size
    assert placed_obstacle(box, "relative_to_drone", None) is None
    with pytest.raises(ValueError):
        placed_obstacle(box, "nearby", (0.0, 0.0))


def test_altitude_hold_speed_is_proportional_and_limited():
    assert altitude_hold_speed(None, 1.5, 0.6, 0.3) == 0.0
    assert altitude_hold_speed(1.3, 1.5, 0.6, 0.3) == pytest.approx(0.12)
    assert altitude_hold_speed(0.0, 1.5, 0.6, 0.3) == 0.3
    assert altitude_hold_speed(3.0, 1.5, 0.6, 0.3) == -0.3
