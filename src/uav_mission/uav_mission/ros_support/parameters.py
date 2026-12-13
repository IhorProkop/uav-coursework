from typing import Any, Dict, Mapping

from rclpy.exceptions import ParameterUninitializedException
from rclpy.node import Node
from rclpy.parameter import Parameter

TEXT = Parameter.Type.STRING
NUMBER = Parameter.Type.DOUBLE
INTEGER = Parameter.Type.INTEGER
FLAG = Parameter.Type.BOOL
NUMBERS = Parameter.Type.DOUBLE_ARRAY
TEXTS = Parameter.Type.STRING_ARRAY


class MissingParameterError(RuntimeError):
    pass


def load_parameters(node: Node, specification: Mapping[str, Parameter.Type]) -> Dict[str, Any]:
    values: Dict[str, Any] = {}
    missing = []
    for name, kind in specification.items():
        if not node.has_parameter(name):
            node.declare_parameter(name, kind)
        try:
            values[name] = node.get_parameter(name).value
        except ParameterUninitializedException:
            missing.append(name)
            continue
        if values[name] is None:
            missing.append(name)
    if missing:
        raise MissingParameterError(
            f"node '{node.get_name()}' is missing parameters: {', '.join(sorted(missing))}"
        )
    return values
