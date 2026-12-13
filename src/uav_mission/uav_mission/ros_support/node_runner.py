import sys
from typing import Callable

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

from .parameters import MissingParameterError


class NodeFinished(Exception):
    pass


def run_node(factory: Callable[[], Node], args=None) -> int:
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    exit_code = 0
    try:
        node = factory()
        rclpy.spin(node)
    except NodeFinished:
        exit_code = 0
    except MissingParameterError as error:
        print(f"configuration error: {error}", file=sys.stderr)
        exit_code = 2
    except (KeyboardInterrupt, ExternalShutdownException):
        exit_code = 0
    finally:
        if node is not None:
            shutdown_hook = getattr(node, "on_shutdown", None)
            if shutdown_hook is not None and rclpy.ok():
                shutdown_hook()
            node.destroy_node()
        if rclpy.ok():
            rclpy.try_shutdown()
    return exit_code
