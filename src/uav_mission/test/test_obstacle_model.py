import xml.etree.ElementTree as ElementTree

import pytest

from uav_mission.core.obstacle_model import (
    BoxObstacle,
    box_sdf,
    obstacles_from_lists,
    remove_command,
    service_succeeded,
    spawn_command,
)


def test_box_sdf_is_valid_xml_with_pose_on_the_floor():
    sdf = box_sdf(BoxObstacle("t4_box", 6.1, 1.1, (0.4, 0.4, 2.0)))
    root = ElementTree.fromstring(sdf)
    model = root.find("model")
    assert model.get("name") == "t4_box"
    assert model.find("static").text == "true"
    assert model.find("pose").text == "6.1 1.1 1.0 0 0 0"
    assert model.find("link/collision/geometry/box/size").text == "0.4 0.4 2.0"


def test_spawn_command_targets_world_create_service():
    command = spawn_command("maze", BoxObstacle("box", 1.0, 2.0, (0.5, 0.5, 1.0)), 3000)
    assert command[:4] == ["gz", "service", "-s", "/world/maze/create"]
    assert command[command.index("--timeout") + 1] == "3000"
    assert command[-1].startswith("sdf: '<?xml")


def test_remove_command_names_the_model():
    command = remove_command("maze", "box", 1000)
    assert "/world/maze/remove" in command
    assert command[-1] == 'name: "box" type: MODEL'


def test_service_output_is_checked():
    assert service_succeeded("data: true\n")
    assert not service_succeeded("data: false\n")
    assert not service_succeeded("")


def test_obstacles_are_built_from_parameter_lists():
    obstacles = obstacles_from_lists("t3", [2.6, 3.0], [0.85, 1.0], [0.4, 0.4, 2.0])
    assert [item.name for item in obstacles] == ["t3_0", "t3_1"]
    assert obstacles[1].x == 3.0 and obstacles[1].size == (0.4, 0.4, 2.0)


@pytest.mark.parametrize(
    "xs, ys, size",
    [([1.0], [], [0.4, 0.4, 2.0]), ([1.0], [1.0], [0.4, 0.0, 2.0]), ([1.0], [1.0], [1.0])],
)
def test_bad_obstacle_definitions_are_rejected(xs, ys, size):
    with pytest.raises(ValueError):
        obstacles_from_lists("t3", xs, ys, size)


def test_obstacle_name_must_be_safe():
    with pytest.raises(ValueError):
        BoxObstacle("///", 0.0, 0.0, (1.0, 1.0, 1.0))
