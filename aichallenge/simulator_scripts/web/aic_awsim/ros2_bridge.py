"""Expose Agent API vehicles as the ROS 2 topics AWSIM publishes natively (source an Autoware workspace first)."""
import array
import base64
import queue
import threading
import time

import rclpy
from autoware_auto_control_msgs.msg import AckermannControlCommand
from autoware_auto_vehicle_msgs.msg import (ControlModeReport, GearCommand, GearReport, HazardLightsCommand,
                                            HazardLightsReport, SteeringReport, TurnIndicatorsCommand,
                                            TurnIndicatorsReport, VelocityReport)
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Point, Vector3
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, Imu, LaserScan, NavSatFix, NavSatStatus
from std_msgs.msg import Bool, Empty, Float32MultiArray, String
from tier4_vehicle_msgs.msg import ActuationCommandStamped, VehicleEmergencyStamped

from .client import AdminClient, AwsimError, VehicleClient
from .ros2_convert import ackermann_to_control, actuation_to_control, gear_name, mgrs_to_latlon, race_states, stamp

try:  # built in the racingkart workspace, not in Autoware
    from v2x_msgs.msg import V2XVehiclePosition, V2XVehiclePositionArray
except ImportError:
    V2XVehiclePositionArray = None

CONTROL_TTL_MS = 500
STATE_INTERVAL = 0.5
CLOCK_LEAD = 0.05  # /clock runs ahead of the last sample by at most this, so a hidden (paused) tab stops time
V2X_WAIT = 0.1  # longest wait for every peer's next GNSS sample
V2X_STALE = 1.0
V2X_SIGMA = Vector3(x=0.005, y=0.005, z=0.01)
GEARS = {"PARKING": GearReport.PARK, "REVERSE": GearReport.REVERSE, "NEUTRAL": GearReport.NEUTRAL,
         "DRIVE": GearReport.DRIVE}
TURNS = {TurnIndicatorsCommand.ENABLE_LEFT: "LEFT", TurnIndicatorsCommand.ENABLE_RIGHT: "RIGHT"}
TURN_REPORTS = {"LEFT": TurnIndicatorsReport.ENABLE_LEFT, "RIGHT": TurnIndicatorsReport.ENABLE_RIGHT}
RELIABLE = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
BEST_EFFORT = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)


class _Domain:
    """A node in its own DDS domain, spun on a background thread."""

    def __init__(self, domain_id, name):
        self.context = rclpy.Context()
        self.context.init(domain_id=domain_id)
        self.node = rclpy.create_node(name, context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self._spin, daemon=True)
        self.thread.start()

    def _spin(self):
        try:
            self.executor.spin()
        except ExternalShutdownException:
            pass

    def close(self):
        self.context.try_shutdown()
        self.thread.join(timeout=2)


def _ros_time(sim_time):
    sec, nanosec = stamp(sim_time)
    return Time(sec=sec, nanosec=nanosec)


class _Car:
    """One vehicle: its Agent API session and its ROS domain."""

    def __init__(self, bridge, vehicle_id, domain_id, steer_source):
        self.bridge = bridge
        self.vehicle_id = vehicle_id
        self.name = "d%d" % vehicle_id
        self.vehicle = VehicleClient(bridge.host, bridge.base_port, vehicle_id)
        self.domain = _Domain(domain_id, "awsim_web_bridge_%s" % self.name)
        self.log = self.domain.node.get_logger()
        self.command_id = 0  # never reset: a command sent while reconnecting would make AWSIM reject the lower ids after it
        self.heading_rate = 0.0
        self.clock = -1.0
        self.clock_lock = threading.Lock()
        self.anchor = None  # (sim time, monotonic time) of the newest sample
        self.grid = None
        self.position = None  # (Point, monotonic time, sim time) of the latest GNSS sample
        self.gnss_since = None  # monotonic time of the first published GNSS fix
        self.v2x_sent = {}
        self.v2x_last = 0.0

        car = self.domain.node
        self.velocity = car.create_publisher(VelocityReport, "/vehicle/status/velocity_status", RELIABLE)
        self.steering = car.create_publisher(SteeringReport, "/vehicle/status/steering_status", RELIABLE)
        self.gear = car.create_publisher(GearReport, "/vehicle/status/gear_status", RELIABLE)
        self.mode = car.create_publisher(ControlModeReport, "/vehicle/status/control_mode", RELIABLE)
        self.turn = car.create_publisher(TurnIndicatorsReport, "/vehicle/status/turn_indicators_status", RELIABLE)
        self.hazard = car.create_publisher(HazardLightsReport, "/vehicle/status/hazard_lights_status", RELIABLE)
        self.imu = car.create_publisher(Imu, "/sensing/imu/imu_raw", QoSProfile(depth=100))
        self.gnss = car.create_publisher(NavSatFix, "/sensing/gnss/nav_sat_fix", RELIABLE)
        self.image = car.create_publisher(Image, "/sensing/camera/image_raw", BEST_EFFORT)
        self.camera_info = car.create_publisher(CameraInfo, "/sensing/camera/camera_info", BEST_EFFORT)
        self.scan = car.create_publisher(LaserScan, "/sensing/lidar/scan", QoSProfile(
            depth=5, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.state = car.create_publisher(String, "/awsim/state", LATCHED)
        self.awsim_status = car.create_publisher(Float32MultiArray, "/awsim/status", QoSProfile(depth=10))
        self.clock_pub = car.create_publisher(Clock, "/clock", BEST_EFFORT)
        self.v2x = None if V2XVehiclePositionArray is None else car.create_publisher(
            V2XVehiclePositionArray, "/v2x/vehicle_positions", QoSProfile(depth=10))
        if steer_source == "ackermann":
            car.create_subscription(AckermannControlCommand, "/control/command/control_cmd", lambda m: self._control(
                ackermann_to_control(m.lateral.steering_tire_angle, m.longitudinal.acceleration)), RELIABLE)
        else:
            car.create_subscription(ActuationCommandStamped, "/control/command/actuation_cmd", lambda m: self._control(
                actuation_to_control(m.actuation.accel_cmd, m.actuation.brake_cmd, m.actuation.steer_cmd)), RELIABLE)
        car.create_subscription(GearCommand, "/control/command/gear_cmd", self._gear, RELIABLE)
        self.commands = {"turn_indicators": "NONE", "hazard_lights": False, "emergency": False}
        car.create_subscription(TurnIndicatorsCommand, "/control/command/turn_indicators_cmd", lambda m: self._command(
            turn_indicators=TURNS.get(m.command, "NONE")), RELIABLE)
        car.create_subscription(HazardLightsCommand, "/control/command/hazard_lights_cmd", lambda m: self._command(
            hazard_lights=m.command == HazardLightsCommand.ENABLE), RELIABLE)
        car.create_subscription(VehicleEmergencyStamped, "/control/command/emergency_cmd", lambda m: self._command(
            emergency=bool(m.emergency)), RELIABLE)
        self.explain_text = None
        car.create_subscription(String, "/vehicle/status/explain", self._explain, LATCHED)
        car.create_subscription(Bool, "/awsim/control_mode_request_topic", lambda m: self.bridge.send(
            self.vehicle, self.log, type="control_mode_request", autonomous=m.data), RELIABLE)
        threading.Thread(target=self._run, daemon=True).start()

    def _control(self, command):
        if command is None or self.vehicle.episode_id is None:
            return
        self.command_id += 1
        self.bridge.send(self.vehicle, self.log, type="control", cmd_id=self.command_id,
                         episode_id=self.vehicle.episode_id, steer_angle_rad=command[0], accel_mps2=command[1],
                         ttl_ms=CONTROL_TTL_MS)

    def _operation(self, op, **message):
        hello = self.vehicle.hello
        if hello is None or op not in hello.get("operations", ()):  # an older AWSIM lacks it
            return
        self.bridge.send(self.vehicle, self.log, **message)

    def _explain(self, msg):
        self.explain_text = msg.data  # transient local: may arrive before the browser connects
        self._operation("explain", type="explain", text=msg.data)

    def _gear(self, msg):
        self._operation("gear", type="gear_request", gear=gear_name(msg.command))

    def _command(self, **change):
        """Turn indicators, hazard lights and emergency travel together, as AWSIM combines them."""
        self.commands.update(change)
        self._operation("vehicle_command", type="vehicle_command", **self.commands)

    def _sensor(self, message):
        data, now = message["data"], _ros_time(message["sim_time"])
        if self.anchor is None or message["sim_time"] > self.anchor[0]:
            self.anchor = (message["sim_time"], time.monotonic())
        self.tick_clock(message["sim_time"], now)
        if message["sensor"] == "vehicle_status":
            self._vehicle_status(data, now)
        elif message["sensor"] == "imu":
            msg = Imu()
            msg.header.stamp, msg.header.frame_id = now, "imu_link"
            for source, target in (("angular_velocity", msg.angular_velocity), ("orientation", msg.orientation),
                                   ("linear_acceleration", msg.linear_acceleration)):
                for axis, value in data[source].items():
                    setattr(target, axis, float(value))
            self.heading_rate = msg.angular_velocity.z
            self.imu.publish(msg)
        elif message["sensor"] == "awsim_status":
            self.awsim_status.publish(Float32MultiArray(data=[float(v) for v in data["values"]]))
        elif message["sensor"] == "camera":
            self._camera(data, now)
        elif message["sensor"] == "lidar":
            scan = LaserScan(angle_min=float(data["angle_min"]), angle_max=float(data["angle_max"]),
                             angle_increment=float(data["angle_increment"]), scan_time=float(data["scan_time"]),
                             range_min=float(data["range_min"]), range_max=float(data["range_max"]))
            scan.header.stamp, scan.header.frame_id = now, data["frame"]
            scan.ranges = array.array("f", base64.b64decode(data["ranges"]))  # little-endian float32, +inf kept
            scan.time_increment = scan.scan_time / len(scan.ranges) if len(scan.ranges) else 0.0
            self.scan.publish(scan)
        elif message["sensor"] == "gnss":
            position = data["position"]
            point = Point(x=float(position["x"]), y=float(position["y"]), z=float(position["z"]))
            self.position = (point, time.monotonic(), message["sim_time"])
            if self.grid:
                msg = NavSatFix()
                msg.header.stamp, msg.header.frame_id = now, "gnss_link"
                msg.status.status, msg.status.service = NavSatStatus.STATUS_FIX, NavSatStatus.SERVICE_GPS
                msg.latitude, msg.longitude = mgrs_to_latlon(self.grid, point.x, point.y)
                msg.altitude = point.z
                self.gnss.publish(msg)
                self.gnss_since = self.gnss_since or time.monotonic()

    def _camera(self, data, now):
        width, height = int(data["width"]), int(data["height"])
        image = Image(height=height, width=width, encoding=data["encoding"], is_bigendian=0, step=width * 3)
        image.header.stamp, image.header.frame_id = now, data["frame"]
        image.data = array.array("B", base64.b64decode(data["data"]))
        info = CameraInfo(height=height, width=width, distortion_model="plumb_bob", d=[float(v) for v in data["d"]],
                          k=[float(v) for v in data["k"]], p=[float(v) for v in data["p"]])
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.header = image.header
        self.image.publish(image)
        self.camera_info.publish(info)

    def tick_clock(self, sim_time, now=None):
        with self.clock_lock:
            if sim_time <= self.clock:
                return
            self.clock = sim_time
            self.clock_pub.publish(Clock(clock=now or _ros_time(sim_time)))  # inside the lock so /clock never steps back

    def extrapolate_clock(self, now):
        """Publishes /clock at the loop rate (200 Hz like native AWSIM) between the samples' sim times."""
        anchor = self.anchor
        if anchor is not None:
            self.tick_clock(anchor[0] + min(now - anchor[1], CLOCK_LEAD))

    def _vehicle_status(self, data, now):
        velocity = VelocityReport()
        velocity.header.stamp, velocity.header.frame_id = now, "base_link"
        velocity.longitudinal_velocity = float(data["longitudinal_velocity_mps"])
        velocity.lateral_velocity = float(data["lateral_velocity_mps"])
        velocity.heading_rate = self.heading_rate
        self.velocity.publish(velocity)
        self.steering.publish(SteeringReport(stamp=now, steering_tire_angle=float(data["steering_angle_rad"])))
        self.gear.publish(GearReport(stamp=now, report=GEARS[data["gear"]]))
        autonomous = data["control_mode"] == "autonomous"
        self.mode.publish(ControlModeReport(
            stamp=now, mode=ControlModeReport.AUTONOMOUS if autonomous else ControlModeReport.MANUAL))
        # Agent API has no turn-signal input, so the lights are always off.
        signal = data.get("turn_signal", "NONE")  # as VehicleReportRos2Publisher reports Vehicle.Signal
        self.turn.publish(TurnIndicatorsReport(stamp=now, report=TURN_REPORTS.get(signal, TurnIndicatorsReport.DISABLE)))
        self.hazard.publish(HazardLightsReport(
            stamp=now, report=HazardLightsReport.ENABLE if signal == "HAZARD" else HazardLightsReport.DISABLE))

    def publish_v2x(self, cars, now):
        """Sends the other cars' GNSS positions like AWSIM's V2X fanout, once each has a new sample.

        A repeated sample has dt = 0 for the receiver's tracker, which then predicts that car as stopped.
        """
        if self.v2x is None or self.clock < 0:
            return
        others = [c for c in cars if c is not self and c.position is not None and now - c.position[1] <= V2X_STALE]
        fresh = [c.position[2] > self.v2x_sent.get(c.name, -1.0) for c in others]
        if not any(fresh) or (not all(fresh) and now - self.v2x_last < V2X_WAIT):
            return
        msg = V2XVehiclePositionArray()
        msg.header.stamp, msg.header.frame_id = _ros_time(self.clock), "map"
        for other in others:
            point, _, sim_time = other.position
            element = V2XVehiclePosition(vehicle_id=other.name, position=point, covariance=V2X_SIGMA)
            element.header.stamp, element.header.frame_id = _ros_time(sim_time), "map"
            msg.vehicles.append(element)
            self.v2x_sent[other.name] = sim_time
        self.v2x.publish(msg)
        self.v2x_last = now

    def _session(self):
        hello = self.vehicle.connect(client_name="ros2-bridge")
        gnss = next(s for s in hello["sensors"] if s["name"] == "gnss")
        self.grid = gnss.get("mgrs_grid")
        if not self.grid:
            self.log.warning("AWSIM reported no MGRS grid; /sensing/gnss/nav_sat_fix is not published")
        # Only ask for what this AWSIM offers: an unknown name makes the whole subscribe fail.
        extra = tuple(s["name"] for s in hello["sensors"] if s["name"] in ("camera", "lidar") and s["state"] != "disabled")
        if "vehicle_command" in hello.get("operations", ()):  # AWSIM versions with awsim_status also have vehicle_command
            extra += ("awsim_status",)
        self.commands = {"turn_indicators": "NONE", "hazard_lights": False, "emergency": False}
        self.vehicle.subscribe(("vehicle_status", "imu", "gnss") + extra)
        if self.explain_text is not None:
            self._operation("explain", type="explain", text=self.explain_text)
        self.log.info("connected to vehicle %d" % self.vehicle_id)
        while True:
            try:
                message = self.vehicle.messages.get(timeout=0.5)
            except queue.Empty:
                continue
            kind = message.get("type")
            if kind == "sensor":
                self._sensor(message)
            elif kind == "_disconnected":
                raise AwsimError(message.get("error", "disconnected"))
            elif kind == "control_expired":
                self.log.warning("control expired: no command for %d ms, AWSIM brakes" % CONTROL_TTL_MS,
                                 throttle_duration_sec=5.0)
            elif kind == "op_ack" and message.get("op") == "gear" and message["status"] == "rejected":
                self.log.warning("gear rejected: %s" % message["reason"], throttle_duration_sec=5.0)
            elif kind == "control_ack" and message["status"] == "rejected" and message["reason"] != "superseded":
                self.log.warning("control rejected: %s" % message["reason"], throttle_duration_sec=5.0)

    def _run(self):
        while True:
            try:
                if not self.bridge.endpoint_open(self.vehicle_id):
                    raise AwsimError("no browser endpoint")
                self._session()
            except (AwsimError, OSError) as error:  # OSError covers TimeoutError
                self.log.info("waiting for AWSIM vehicle %d: %s" % (self.vehicle_id, error), throttle_duration_sec=10.0)
            self.vehicle.close()
            self.position = None
            self.gnss_since = None  # a reconnected page must stream GNSS again before Ready
            self.anchor = None
            self.v2x_sent = {}
            with self.clock_lock:
                self.clock = -1.0
            time.sleep(1)

    def close(self):
        self.vehicle.close()
        self.domain.close()


class Ros2Bridge:
    """Vehicle N on domain base_domain + N - 1; race administration on domain 0, as AWSIM does natively."""

    def __init__(self, host="127.0.0.1", base_port=50051, vehicle_ids=(1,), base_domain=1, steer_source="ackermann",
                 endpoint_open=lambda index: True):
        # A relay in this process tells when a port listens; connecting earlier can self-connect on loopback.
        self.endpoint_open = endpoint_open
        self.host, self.base_port = host, base_port
        self.admin = AdminClient(host, base_port)
        self.admin_connected = False
        self.admins = _Domain(0, "awsim_web_bridge_admin")
        self.log = self.admins.node.get_logger()
        self.clock = -1.0
        self.published_states = (None, None)
        self.published_laps = ""
        admin = self.admins.node
        self.admin_state = admin.create_publisher(String, "/admin/awsim/state", LATCHED)
        self.admin_clock = admin.create_publisher(Clock, "/clock", BEST_EFFORT)
        admin.create_subscription(Bool, "/admin/awsim/start",
                                  lambda m: m.data and self.send(self.admin, self.log, type="start"), LATCHED)
        admin.create_subscription(Empty, "/admin/awsim/reset",
                                  lambda m: self.send(self.admin, self.log, type="reset"), RELIABLE)
        if V2XVehiclePositionArray is None and len(vehicle_ids) > 1:
            self.log.warning("v2x_msgs not found (source the racingkart workspace); /v2x/vehicle_positions is off")
        self.cars = [_Car(self, i, base_domain + i - 1, steer_source) for i in vehicle_ids]

    @staticmethod
    def send(client, log, **message):
        try:
            client.send(message)
        except (AwsimError, OSError) as error:
            log.warning("dropped %s: %s" % (message["type"], error), throttle_duration_sec=5.0)

    def tick_clock(self, sim_time):
        if sim_time < 0 or self.clock - 1.0 < sim_time <= self.clock:  # a much earlier time is a reloaded page
            return
        self.clock = sim_time
        self.admin_clock.publish(Clock(clock=_ros_time(sim_time)))

    def _poll_state(self):
        if not self.admin_connected:
            if not self.endpoint_open(0):
                raise AwsimError("no browser endpoint")
            self.admin.connect(client_name="ros2-bridge")
            self.admin_connected = True
        reply = self.admin.get_state()
        states = race_states(reply["race_state"], reply["ready"])
        # Ready triggers the orchestrator's initial pose, which needs GNSS already flowing.
        located = [car.state for car in self.cars if car.gnss_since and time.monotonic() - car.gnss_since >= 1.0]
        publishers = (located, [self.admin_state])
        for topic, state, published, targets in zip(("/awsim/state", "/admin/awsim/state"), states,
                                                    self.published_states, publishers):
            if state is None:
                continue
            for target in targets:  # resent every poll like native AWSIM, so volatile late subscribers see it
                target.publish(String(data=state))
            if state != published:
                self.log.info("%s: %s" % (topic, state))
        self.published_states = states
        laps = " ".join("d%d=%d" % (v["vehicle_id"], v["laps"]) for v in reply.get("vehicles", []))
        if laps != self.published_laps:
            self.log.info("laps: %s" % laps)  # the browser HUD has no ROS loopback, so laps show here
            self.published_laps = laps
        while True:
            try:
                message = self.admin.messages.get_nowait()
            except queue.Empty:
                return
            if message["type"] in ("op_ack", "op_done"):
                self.log.info("%s %s %s" % (message["op"], message["status"], message.get("reason", "")))
            elif message["type"] == "_disconnected":
                raise AwsimError(message.get("error", "disconnected"))

    def run(self):
        next_poll = next_tick = 0.0
        try:
            while True:
                now = time.monotonic()
                for car in self.cars:
                    car.extrapolate_clock(now)
                    car.publish_v2x(self.cars, now)
                self.tick_clock(max(car.clock for car in self.cars))  # domain 0 follows the newest car once a tick
                if now >= next_poll:
                    next_poll = now + STATE_INTERVAL
                    try:
                        self._poll_state()
                    except (AwsimError, OSError) as error:  # OSError covers TimeoutError
                        self.log.info("waiting for AWSIM: %s" % error, throttle_duration_sec=10.0)
                        self.admin.close()
                        self.admin_connected = False
                        self.published_states = (None, None)
                        next_poll = now + 1
                next_tick = max(next_tick + 0.005, now)
                time.sleep(max(0.0, next_tick - time.monotonic()))
        except KeyboardInterrupt:
            pass
        finally:
            for car in self.cars:
                car.close()
            self.admin.close()
            self.admins.close()


def run(**options):
    Ros2Bridge(**options).run()
