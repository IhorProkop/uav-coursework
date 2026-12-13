import time
from typing import Any, Callable, Dict, Optional

from ardupilot_msgs.msg import Status
from ardupilot_msgs.srv import ArmMotors, ModeSwitch, Takeoff
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Empty, String
from std_srvs.srv import Trigger

from ..core.flight_supervision import (
    FlightSupervisor,
    SupervisionAction,
    SupervisionLimits,
)
from ..core.mission_fsm import AIRBORNE_STATES, MissionState, MissionStateMachine
from ..core.mission_flow import (
    LandingDetector,
    PlanFeedback,
    Step,
    StepKind,
    TakeoffMonitor,
    following_step,
    hold_step,
    landing_outcome,
    mission_state_payload,
    replanning_step,
    waiting_for_path_step,
    waypoint_result_payload,
)
from ..core.mission_progress import MissionProgress
from ..core.readiness import readiness_report
from ..core.route import route_from_axes
from ..core.service_calls import ServiceCallTracker
from ..ros_support.messages import (
    LATCHED,
    RELIABLE,
    json_message,
    parse_json,
    path_message,
    pose_message,
    stamp_key,
)
from ..ros_support.height_source import AutopilotPose
from ..ros_support.node_runner import NodeFinished, run_node
from ..ros_support.parameters import FLAG, INTEGER, NUMBER, NUMBERS, TEXT, load_parameters
from ..ros_support.pose_source import PoseSource
from ..ros_support.service_caller import ServiceCaller

PARAMETERS = {
    "scenario": TEXT,
    "frames.map": TEXT,
    "frames.body": TEXT,
    "topics.mission_state": TEXT,
    "topics.mission_goal": TEXT,
    "topics.mission_route": TEXT,
    "topics.mission_events": TEXT,
    "topics.waypoint_results": TEXT,
    "topics.plan_info": TEXT,
    "topics.planner_status": TEXT,
    "topics.replan_request": TEXT,
    "topics.safety_status": TEXT,
    "topics.map": TEXT,
    "topics.scan": TEXT,
    "topics.odometry": TEXT,
    "topics.autopilot_status": TEXT,
    "topics.autopilot_pose": TEXT,
    "services.prearm_check": TEXT,
    "services.mode_switch": TEXT,
    "services.arm_motors": TEXT,
    "services.takeoff": TEXT,
    "route.code": TEXT,
    "route.offsets_x": NUMBERS,
    "route.offsets_y": NUMBERS,
    "mission.fly": FLAG,
    "mission.waypoint_tolerance": NUMBER,
    "mission.flight_altitude": NUMBER,
    "mission.takeoff_altitude_ratio": NUMBER,
    "mission.stabilize_duration": NUMBER,
    "mission.hold_duration": NUMBER,
    "mission.max_reapproach_attempts": INTEGER,
    "mission.control_period": NUMBER,
    "mission.finish_linger": NUMBER,
    "autopilot.guided_mode": INTEGER,
    "autopilot.land_mode": INTEGER,
    "service.max_attempts": INTEGER,
    "service.retry_period": NUMBER,
    "timeouts.readiness": NUMBER,
    "timeouts.data_age": NUMBER,
    "timeouts.prearm": NUMBER,
    "timeouts.service_call": NUMBER,
    "timeouts.takeoff": NUMBER,
    "timeouts.path_wait": NUMBER,
    "timeouts.leg": NUMBER,
    "timeouts.replan": NUMBER,
    "timeouts.mission": NUMBER,
    "timeouts.landing": NUMBER,
    "timeouts.disarm_grace": NUMBER,
    "timeouts.safety_status": NUMBER,
    "timeouts.stop_before_replan": NUMBER,
    "timeouts.landed_confirmation": NUMBER,
}


class MissionManager(Node):
    def __init__(self):
        super().__init__("mission_manager")
        self._p = load_parameters(self, PARAMETERS)
        p = self._p
        self._route = route_from_axes(p["route.code"], p["route.offsets_x"], p["route.offsets_y"])
        self._fsm = MissionStateMachine(clock=time.monotonic)
        self._progress: Optional[MissionProgress] = None
        self._pose = PoseSource(self, p["frames.map"], p["frames.body"])
        self._autopilot = AutopilotPose(self, p["topics.autopilot_pose"])
        self._calls = ServiceCaller(
            ServiceCallTracker(
                p["service.max_attempts"], p["service.retry_period"], p["timeouts.service_call"]
            )
        )
        self._supervisor = FlightSupervisor(
            SupervisionLimits(
                disarm_grace=p["timeouts.disarm_grace"],
                mission_timeout=p["timeouts.mission"],
                safety_status_timeout=p["timeouts.safety_status"],
                stop_before_replan=p["timeouts.stop_before_replan"],
            )
        )
        self._feedback = PlanFeedback()
        self._takeoff_monitor = self._new_takeoff_monitor()
        self._landing = LandingDetector(p["timeouts.landed_confirmation"])
        self._start_point = None
        self._last_seen: Dict[str, float] = {}
        self._status: Optional[Status] = None
        self._safety: Optional[Dict[str, Any]] = None
        self._safety_seen_at: Optional[float] = None
        self._entry_done = False
        self._takeoff_started_at: Optional[float] = None
        self._leg_started_at = 0.0
        self._last_wait_log = 0.0
        self._finished_at: Optional[float] = None
        self._last_reason = ""

        self._state_publisher = self.create_publisher(String, p["topics.mission_state"], LATCHED)
        self._goal_publisher = self.create_publisher(
            PoseStamped, p["topics.mission_goal"], LATCHED
        )
        self._route_publisher = self.create_publisher(Path, p["topics.mission_route"], LATCHED)
        self._event_publisher = self.create_publisher(String, p["topics.mission_events"], RELIABLE)
        self._result_publisher = self.create_publisher(
            String, p["topics.waypoint_results"], RELIABLE
        )
        self._replan_publisher = self.create_publisher(Empty, p["topics.replan_request"], RELIABLE)

        self.create_subscription(Status, p["topics.autopilot_status"], self._on_status, 10)
        self.create_subscription(
            Odometry, p["topics.odometry"], self._seen("odometry"), qos_profile_sensor_data
        )
        self.create_subscription(
            LaserScan, p["topics.scan"], self._seen("scan"), qos_profile_sensor_data
        )
        self.create_subscription(OccupancyGrid, p["topics.map"], self._seen("map"), LATCHED)
        self.create_subscription(
            String,
            p["topics.plan_info"],
            lambda message: self._feedback.on_plan_info(parse_json(message)),
            RELIABLE,
        )
        self.create_subscription(
            String,
            p["topics.planner_status"],
            lambda message: self._feedback.on_planner_status(parse_json(message)),
            RELIABLE,
        )
        self.create_subscription(String, p["topics.safety_status"], self._on_safety, RELIABLE)

        self._prearm = self.create_client(Trigger, p["services.prearm_check"])
        self._mode = self.create_client(ModeSwitch, p["services.mode_switch"])
        self._arm = self.create_client(ArmMotors, p["services.arm_motors"])
        self._takeoff = self.create_client(Takeoff, p["services.takeoff"])

        self._handlers: Dict[MissionState, Callable[[float], None]] = {
            MissionState.WAITING_FOR_SYSTEM: self._waiting_for_system,
            MissionState.PREARM_CHECK: self._prearm_check,
            MissionState.READY: self._ready,
            MissionState.SETTING_GUIDED: self._setting_guided,
            MissionState.ARMING: self._arming,
            MissionState.TAKING_OFF: self._taking_off,
            MissionState.WAITING_FOR_PATH: self._waiting_for_path,
            MissionState.FOLLOWING_PATH: self._following_path,
            MissionState.REPLANNING: self._replanning,
            MissionState.HOLDING_AT_WAYPOINT: self._holding,
            MissionState.LANDING: self._landing_started,
            MissionState.WAITING_FOR_LANDING: self._waiting_for_landing,
            MissionState.FAILSAFE_LANDING: self._failsafe_landing,
            MissionState.FINISHED: self._terminal,
            MissionState.FAILED: self._terminal,
        }
        self._publish_state("node started")
        self._event("mission_manager_started", scenario=p["scenario"], route=p["route.code"])
        self.create_timer(p["mission.control_period"], self._tick)
        self.get_logger().info(
            f"scenario '{p['scenario']}', route {p['route.code']} with "
            f"{len(self._route.offsets)} waypoints, tolerance {p['mission.waypoint_tolerance']} m"
        )

    def _new_takeoff_monitor(self) -> TakeoffMonitor:
        p = self._p
        return TakeoffMonitor(
            p["mission.flight_altitude"],
            p["mission.takeoff_altitude_ratio"],
            p["mission.stabilize_duration"],
        )

    def _seen(self, name: str):
        def callback(_message) -> None:
            self._last_seen[name] = time.monotonic()

        return callback

    def _on_status(self, message: Status) -> None:
        self._status = message
        self._last_seen["autopilot status"] = time.monotonic()

    def _on_safety(self, message: String) -> None:
        payload = parse_json(message)
        if payload is not None:
            self._safety = payload
            self._safety_seen_at = time.monotonic()

    def _event(self, name: str, **fields: Any) -> None:
        payload = {"source": "mission_manager", "event": name, "state": self._fsm.state.value}
        payload.update(fields)
        self._event_publisher.publish(json_message(payload))

    def _publish_state(self, reason: str) -> None:
        progress = self._progress
        self._state_publisher.publish(
            json_message(
                mission_state_payload(
                    self._fsm.state,
                    reason,
                    self._p["scenario"],
                    progress.current_index if progress else None,
                    len(self._route.offsets),
                    progress.current_target if progress else None,
                    self._start_point,
                    self._p["mission.waypoint_tolerance"],
                )
            )
        )

    def _transition(self, target: MissionState, reason: str) -> None:
        previous = self._fsm.state
        self._fsm.transition_to(target, reason)
        self._last_reason = reason
        self._calls.invalidate()
        self._entry_done = False
        text = f"{previous.value} -> {target.value}: {reason}"
        if target in (MissionState.FAILED, MissionState.FAILSAFE_LANDING):
            self.get_logger().error(text)
        else:
            self.get_logger().info(text)
        self._publish_state(reason)
        self._event("state_changed", previous=previous.value, reason=reason)

    def _fail(self, reason: str) -> None:
        if self._fsm.state in AIRBORNE_STATES:
            self._transition(MissionState.FAILSAFE_LANDING, reason)
        elif not self._fsm.is_terminal:
            self._transition(MissionState.FAILED, reason)

    def _apply(self, step: Step) -> bool:
        if step.kind is StepKind.FAIL:
            self._fail(step.reason)
            return True
        if step.kind is StepKind.ADVANCE:
            self._transition(step.state, step.reason)
            return True
        return False

    def _position(self):
        planar = self._pose.planar()
        return None if planar is None else planar[0]

    def _sim_now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _call_service(self, client, request, label: str, on_success: Callable[[Any], bool]):
        if not self._calls.ready():
            return
        if not client.service_is_ready():
            self._service_failed(label, "service is not available")
            return
        self._event("service_call", service=label, attempt=self._calls.tracker.attempts + 1)

        def on_response(response) -> None:
            if not on_success(response):
                self._service_failed(label, f"rejected: {response}")

        self._calls.call(
            client, request, label, on_response, lambda error: self._service_failed(label, error)
        )

    def _check_pending_timeout(self, now: float) -> None:
        label = self._calls.expired(now)
        if label == "prearm_check":
            self._calls.tracker.retry_later(now)
        elif label is not None:
            self._service_failed(label, "no response before timeout")

    def _service_failed(self, label: str, reason: str) -> None:
        gave_up = self._calls.tracker.record_failure(time.monotonic())
        attempt = self._calls.tracker.attempts
        self._event("service_failed", service=label, reason=reason, attempt=attempt)
        self.get_logger().warn(f"{label} failed ({reason}), attempt {attempt}")
        if not gave_up:
            return
        if self._fsm.state in (MissionState.LANDING, MissionState.FAILSAFE_LANDING):
            self._transition(MissionState.FAILED, f"{label} failed: {reason}")
        else:
            self._fail(f"{label} failed: {reason}")

    def _tick(self) -> None:
        now = time.monotonic()
        self._check_pending_timeout(now)
        if self._fsm.state in AIRBORNE_STATES and self._airborne_checks(now):
            return
        self._handlers[self._fsm.state](now)

    def _airborne_checks(self, now: float) -> bool:
        status = self._status
        result = self._supervisor.check(
            now,
            None if status is None else bool(status.armed),
            self._takeoff_started_at,
            self._safety,
            self._safety_seen_at,
            self._fsm.state is MissionState.FOLLOWING_PATH,
        )
        for name, fields in result.events:
            self._event(name, **fields)
        if result.request_replan:
            self._replan_publisher.publish(Empty())
        if result.action is SupervisionAction.DISARMED:
            self._transition(MissionState.FAILED, result.reason)
            return True
        if result.action is SupervisionAction.FAILSAFE:
            self._fail(result.reason)
            return True
        return False

    def _readiness(self, now: float):
        age = self._p["timeouts.data_age"]
        checks = [
            ("autopilot status", self._fresh("autopilot status", now, age)),
            ("autopilot pose", self._autopilot.age() <= age),
            ("service prearm_check", self._prearm.service_is_ready()),
            ("service mode_switch", self._mode.service_is_ready()),
            ("service arm_motors", self._arm.service_is_ready()),
            ("service takeoff", self._takeoff.service_is_ready()),
            ("topic odometry", self._fresh("odometry", now, age)),
            ("topic scan", self._fresh("scan", now, age)),
            ("topic map", "map" in self._last_seen),
            ("tf map->base_link", self._pose.planar() is not None),
        ]
        return readiness_report(checks)

    def _fresh(self, name: str, now: float, age: float) -> bool:
        seen = self._last_seen.get(name)
        return seen is not None and now - seen <= age

    def _waiting_for_system(self, now: float) -> None:
        report = self._readiness(now)
        if report.is_ready:
            self._event("readiness", checks=report.as_dict(), ready=True)
            self._transition(MissionState.PREARM_CHECK, "all topics, services and TF available")
            return
        if self._fsm.time_in_state() > self._p["timeouts.readiness"]:
            self._event("readiness", checks=report.as_dict(), ready=False)
            self._fail("system not ready: " + ", ".join(report.missing))
            return
        if now - self._last_wait_log > 5.0:
            self._last_wait_log = now
            self.get_logger().info("waiting for: " + ", ".join(report.missing))

    def _prearm_check(self, now: float) -> None:
        if self._fsm.time_in_state() > self._p["timeouts.prearm"]:
            self._fail("pre-arm check did not pass in time")
            return
        if not self._calls.ready() or not self._prearm.service_is_ready():
            return

        def on_response(response) -> None:
            if response.success:
                self._on_prearm_passed(response.message)
            else:
                self._calls.tracker.retry_later(time.monotonic())
                self.get_logger().info(f"pre-arm not passed yet: {response.message}")

        self._calls.call(
            self._prearm,
            Trigger.Request(),
            "prearm_check",
            on_response,
            lambda error: on_response(Trigger.Response(success=False, message=error)),
        )

    def _on_prearm_passed(self, message: str) -> None:
        start = self._position()
        if start is None:
            self._calls.tracker.retry_later(time.monotonic())
            return
        self._start_point = (start[0], start[1])
        targets = self._route.targets_from(self._start_point)
        self._progress = MissionProgress(
            targets,
            self._p["mission.waypoint_tolerance"],
            self._p["mission.hold_duration"],
            self._p["mission.max_reapproach_attempts"],
        )
        stamp = self.get_clock().now().to_msg()
        self._route_publisher.publish(path_message(targets, self._p["frames.map"], stamp))
        self._event(
            "route_loaded",
            route=self._route.code,
            start=self._start_point,
            targets=targets,
            prearm=message,
        )
        self._transition(MissionState.READY, f"pre-arm passed: {message}")

    def _ready(self, now: float) -> None:
        if not self._p["mission.fly"]:
            self._transition(
                MissionState.FINISHED, "readiness scenario completed, flight disabled"
            )
            return
        self._transition(MissionState.SETTING_GUIDED, "starting flight")

    def _mode_request(self, mode: int) -> ModeSwitch.Request:
        request = ModeSwitch.Request()
        request.mode = int(mode)
        return request

    def _setting_guided(self, now: float) -> None:
        mode = self._p["autopilot.guided_mode"]

        def accepted(response) -> bool:
            if response.status and response.curr_mode == mode:
                self._transition(MissionState.ARMING, "GUIDED mode enabled")
                return True
            return False

        self._call_service(self._mode, self._mode_request(mode), "mode_switch guided", accepted)

    def _arming(self, now: float) -> None:
        request = ArmMotors.Request()
        request.arm = True

        def accepted(response) -> bool:
            if response.result:
                self._takeoff_started_at = time.monotonic()
                self._transition(MissionState.TAKING_OFF, "motors armed")
                return True
            return False

        self._call_service(self._arm, request, "arm_motors", accepted)

    def _taking_off(self, now: float) -> None:
        altitude = self._p["mission.flight_altitude"]
        if not self._entry_done:
            request = Takeoff.Request()
            request.alt = float(altitude)

            def accepted(response) -> bool:
                if response.status:
                    self._entry_done = True
                    self._takeoff_monitor = self._new_takeoff_monitor()
                    self._event("takeoff_accepted", altitude=altitude)
                    return True
                return False

            self._call_service(self._takeoff, request, "takeoff", accepted)
            return
        if self._fsm.time_in_state() > self._p["timeouts.takeoff"]:
            self._fail("takeoff altitude not reached in time")
            return
        height = self._autopilot.height
        if self._takeoff_monitor.update(height, self._sim_now()):
            self._event("takeoff_completed", height=height)
            self._transition(MissionState.WAITING_FOR_PATH, f"altitude {height:.2f} m reached")

    def _publish_goal(self) -> None:
        target = self._progress.current_target
        stamp = self.get_clock().now().to_msg()
        self._feedback.new_goal(stamp_key(stamp))
        self._supervisor.clear_replan_request()
        self._goal_publisher.publish(
            pose_message(target, self._p["frames.map"], stamp, self._p["mission.flight_altitude"])
        )
        self._event(
            "goal_published",
            leg=self._progress.current_index,
            target=target,
            goal_stamp=self._feedback.goal_stamp,
        )

    def _waiting_for_path(self, now: float) -> None:
        if not self._entry_done:
            self._entry_done = True
            self._publish_goal()
            return
        step = waiting_for_path_step(
            self._feedback,
            self._fsm.time_in_state(),
            self._p["timeouts.path_wait"],
            self._progress.current_index,
        )
        if step.state is MissionState.FOLLOWING_PATH:
            self._leg_started_at = now
        self._apply(step)

    def _following_path(self, now: float) -> None:
        position = self._position()
        step = following_step(
            self._feedback,
            now - self._leg_started_at,
            self._p["timeouts.leg"],
            None if position is None else self._progress.distance_to_target(position),
            self._progress.tolerance,
            self._progress.current_index,
        )
        if step.state is MissionState.REPLANNING:
            self._feedback.await_new_plan()
        elif step.state is MissionState.HOLDING_AT_WAYPOINT:
            self._progress.begin_hold(self._sim_now())
        self._apply(step)

    def _replanning(self, now: float) -> None:
        step = replanning_step(
            self._feedback, self._fsm.time_in_state(), self._p["timeouts.replan"]
        )
        if step.state is MissionState.FOLLOWING_PATH:
            self._supervisor.clear_replan_request()
        self._apply(step)

    def _holding(self, now: float) -> None:
        if not self._progress.hold_elapsed(self._sim_now()):
            return
        position = self._position()
        if position is None:
            return
        result = self._progress.conclude_hold(position)
        payload = waypoint_result_payload(
            result, self._progress.current_index, self._autopilot.height
        )
        self._result_publisher.publish(json_message(payload))
        self._event("waypoint_result", **payload)
        self._apply(hold_step(result, payload["leg"]))

    def _land_request(self, next_state: Optional[MissionState]) -> None:
        mode = self._p["autopilot.land_mode"]

        def accepted(response) -> bool:
            if response.status and response.curr_mode == mode:
                self._entry_done = True
                self._event("land_mode_enabled")
                if next_state is not None:
                    self._transition(next_state, "LAND mode enabled")
                return True
            return False

        self._call_service(self._mode, self._mode_request(mode), "mode_switch land", accepted)

    def _landing_started(self, now: float) -> None:
        self._land_request(MissionState.WAITING_FOR_LANDING)

    def _landed(self, now: float) -> bool:
        status = self._status
        return self._landing.update(None if status is None else bool(status.flying), now)

    def _waiting_for_landing(self, now: float) -> None:
        if self._landed(now):
            self._event("landing_completed")
            all_within = self._progress is not None and self._progress.all_within_tolerance()
            self._apply(landing_outcome(all_within))
            return
        if self._fsm.time_in_state() > self._p["timeouts.landing"]:
            self._transition(MissionState.FAILED, "landing not confirmed in time")

    def _failsafe_landing(self, now: float) -> None:
        if not self._entry_done:
            self._land_request(None)
            return
        if self._landed(now):
            self._event("landing_completed")
            self._transition(MissionState.FAILED, "failsafe landing completed")
            return
        if self._fsm.time_in_state() > self._p["timeouts.landing"]:
            self._transition(MissionState.FAILED, "failsafe landing not confirmed in time")

    def _terminal(self, now: float) -> None:
        if self._finished_at is None:
            self._finished_at = now
            self._event("mission_finished", success=self._fsm.state is MissionState.FINISHED)
            self._publish_state(self._last_reason)
        if now - self._finished_at > self._p["mission.finish_linger"]:
            raise NodeFinished()


def main(args=None) -> int:
    return run_node(MissionManager, args)
