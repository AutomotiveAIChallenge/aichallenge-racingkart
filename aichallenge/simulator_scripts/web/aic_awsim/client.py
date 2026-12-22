"""Standard-library client for AWSIM Agent API protocol 3."""
import json
import os
import queue
import socket
import struct
import threading
import time

PROTOCOL = 3


class AwsimError(RuntimeError):
    """Base exception for Agent API failures."""


class ProtocolMismatchError(AwsimError):
    pass


class SessionBusyError(AwsimError):
    pass


class ConnectionClosedError(AwsimError):
    pass


class NotReadyError(AwsimError):
    pass


class ApiResponseError(AwsimError):
    def __init__(self, code, message=None):
        self.code = code
        super().__init__("AWSIM Agent API error: %s" % code)


def encode_frame(message):
    payload = json.dumps(message, separators=(",", ":"), allow_nan=False).encode("utf-8")
    if not payload or len(payload) > 1024 * 1024:
        raise ValueError("invalid frame size")
    return struct.pack(">I", len(payload)) + payload


def decode_frame(frame):
    if len(frame) < 4:
        raise ValueError("incomplete frame header")
    length = struct.unpack(">I", frame[:4])[0]
    if not 0 < length <= 1024 * 1024 or len(frame) != length + 4:
        raise ValueError("invalid frame length")
    return json.loads(frame[4:].decode("utf-8"))


class BaseClient:
    MAX_FRAME = 1024 * 1024
    MAX_EVENTS = 1024

    def __init__(self, host="127.0.0.1", port=50051, request_timeout=5.0, token=None):
        self.host, self.port = host, port
        self._token = token or os.environ.get("AWSIM_AGENT_API_TOKEN") or None
        self.request_timeout = request_timeout
        self.sock = None
        self.messages = queue.Queue(maxsize=self.MAX_EVENTS)
        self._replies = queue.Queue()
        self.latest_sensor = {}
        self.control_applied_count = 0
        self.session_id = self.episode_id = None
        self.hello = None
        self._next_id = 1
        self._lock = threading.Lock()
        self._state_lock = threading.Lock()
        self._pending_requests = set()
        self._running = False
        self._thread = None

    def _read_exact(self, size):
        chunks = []
        while size:
            chunk = self.sock.recv(size)
            if not chunk:
                raise OSError("server disconnected")
            chunks.append(chunk)
            size -= len(chunk)
        return b"".join(chunks)

    def _receive_loop(self):
        try:
            while self._running:
                length = struct.unpack(">I", self._read_exact(4))[0]
                if not 0 < length <= self.MAX_FRAME:
                    raise ValueError("invalid frame length")
                msg = json.loads(self._read_exact(length).decode("utf-8"))
                if msg.get("protocol") != PROTOCOL:
                    self._route({"type": "_protocol_mismatch", "protocol": msg.get("protocol")})
                    continue
                if self.session_id and msg.get("session_id") not in (None, self.session_id):
                    continue
                if msg.get("type") == "episode":
                    self.episode_id = msg.get("episode_id")
                if self.episode_id is not None and msg.get("type") in {"control_ack", "control_applied", "control_expired", "op_ack", "op_done"} and msg.get("episode_id") != self.episode_id and msg.get("request_id") not in self._pending_requests:
                    continue
                if msg.get("type") == "sensor":
                    self.latest_sensor[msg.get("sensor")] = msg
                elif msg.get("type") == "control_applied":
                    self.control_applied_count += 1
                self._route(msg)
        except (OSError, ValueError, json.JSONDecodeError) as exc:
            if self._running:
                self._route({"type": "_disconnected", "error": str(exc)})

    def _route(self, msg):
        # Direct replies go to request(); notifications go to the bounded messages queue.
        kind = msg.get("type")
        with self._state_lock:
            reply = kind != "op_done" and msg.get("request_id") in self._pending_requests
        if reply or kind in ("_protocol_mismatch", "_disconnected") or (kind == "error" and msg.get("request_id") is None):
            self._replies.put(msg)
        if not reply:
            self._push_event(msg)

    def _push_event(self, msg):
        while True:
            try:
                self.messages.put_nowait(msg)
                return
            except queue.Full:
                try:
                    self.messages.get_nowait()
                except queue.Empty:
                    pass

    def _token_field(self):
        return {"token": self._token} if self._token else {}

    def _open(self):
        self.session_id = self.episode_id = self.hello = None
        self.messages = queue.Queue(maxsize=self.MAX_EVENTS)
        self._replies = queue.Queue()
        self.latest_sensor = {}
        self.control_applied_count = 0
        self.sock = socket.create_connection((self.host, self.port))
        self._running = True
        self._thread = threading.Thread(target=self._receive_loop, daemon=True)
        self._thread.start()

    def send(self, message):
        if not self.sock:
            raise AwsimError("client is not connected")
        message.setdefault("protocol", PROTOCOL)
        frame = encode_frame(message)
        with self._lock:
            self.sock.sendall(frame)

    def request(self, kind, timeout=None, **fields):
        request_id = str(self._next_id)
        self._next_id += 1
        with self._state_lock:
            self._pending_requests.add(request_id)
        self.send(dict(type=kind, request_id=request_id, **fields))
        deadline = time.monotonic() + (self.request_timeout if timeout is None else timeout)
        deferred = []
        try:
            while time.monotonic() < deadline:
                try:
                    msg = self._replies.get(timeout=max(0.01, deadline - time.monotonic()))
                except queue.Empty:
                    break
                if msg.get("type") == "_protocol_mismatch":
                    raise ProtocolMismatchError("server protocol %r; client protocol is 3" % msg.get("protocol"))
                if msg.get("type") == "_disconnected":
                    raise ConnectionClosedError(msg.get("error", "server disconnected"))
                if msg.get("type") == "error" and msg.get("request_id") in (None, request_id):
                    raise _response_error(msg.get("code"))
                if msg.get("request_id") == request_id:
                    if msg.get("type") == "error":
                        raise _response_error(msg.get("code"))
                    return msg
                deferred.append(msg)
            raise TimeoutError("no response for %s" % kind)
        finally:
            with self._state_lock:
                self._pending_requests.discard(request_id)
                pending = set(self._pending_requests)
            for msg in deferred:
                if msg.get("request_id") in pending:
                    self._replies.put(msg)

    def wait_for(self, kind, timeout=5.0, request_id=None):
        deadline, deferred = time.monotonic() + timeout, []
        try:
            while time.monotonic() < deadline:
                try:
                    msg = self.messages.get(timeout=max(0.01, deadline - time.monotonic()))
                except queue.Empty:
                    break
                if msg.get("type") == kind and request_id in (None, msg.get("request_id")):
                    if kind == "episode":
                        self.episode_id = msg["episode_id"]
                    return msg
                if msg.get("type") == "error":
                    raise _response_error(msg.get("code"))
                deferred.append(msg)
            raise TimeoutError("no %s message" % kind)
        finally:
            for msg in deferred:
                self._push_event(msg)

    def subscribe(self, sensors=("vehicle_status",)):
        return self.request("subscribe", sensors=list(sensors))

    def control(self, cmd_id, episode_id, steer_angle_rad=0.0, accel_mps2=0.0, ttl_ms=200,
                vehicle_id=None, mode=None, valid_until_sim_time=None):
        fields = dict(cmd_id=cmd_id, episode_id=episode_id, steer_angle_rad=steer_angle_rad,
                      accel_mps2=accel_mps2, ttl_ms=ttl_ms)
        for key, value in (("vehicle_id", vehicle_id), ("mode", mode), ("valid_until_sim_time", valid_until_sim_time)):
            if value is not None:
                fields[key] = value
        return self.request("control", **fields)

    def set_control_mode(self, autonomous):
        return self.request("control_mode_request", autonomous=bool(autonomous))

    def set_gear(self, gear):
        """gear: "DRIVE", "REVERSE", "NEUTRAL" or "PARKING"; AWSIM rejects it in manual mode."""
        return self.request("gear_request", gear=gear)

    def set_vehicle_command(self, turn_indicators="NONE", hazard_lights=False, emergency=False):
        """turn_indicators: "NONE", "LEFT" or "RIGHT"; emergency brakes at -3 m/s² until it is cleared."""
        return self.request("vehicle_command", turn_indicators=turn_indicators, hazard_lights=bool(hazard_lights),
                            emergency=bool(emergency))

    def explain(self, text):
        """Shows text at the bottom of this vehicle's view, as /vehicle/status/explain does."""
        return self.request("explain", text=text)

    def close(self):
        self._running = False
        sock, self.sock = self.sock, None
        if sock:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            sock.close()
        if self._thread and self._thread is not threading.current_thread():
            self._thread.join(timeout=1.0)
        self._thread = None

    def __enter__(self):
        if not self.sock:
            self.connect()
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()
        return False


def _response_error(code):
    if code == "incompatible_protocol":
        return ProtocolMismatchError("server requires a different Agent API protocol")
    if code == "too_many_sessions":
        return SessionBusyError("AWSIM listener already has a session (too_many_sessions)")
    if code == "not_ready":
        return NotReadyError("AWSIM is not ready")
    return ApiResponseError(code)


class VehicleClient(BaseClient):
    def __init__(self, host="127.0.0.1", base_port=50051, vehicle_id=1, role="controller", request_timeout=5.0, token=None):
        super().__init__(host, base_port + vehicle_id, request_timeout, token)
        self.base_port, self.vehicle_id, self.role = base_port, vehicle_id, role

    def connect(self, retry_attempts=1, retry_interval=0.5, client_name="python-agent", timeout=None):
        if not 1 <= self.base_port <= 65531 or not 1 <= self.vehicle_id <= 4:
            raise ValueError("base_port or vehicle_id out of range")
        last_error = None
        for attempt in range(retry_attempts):
            try:
                self._open()
                ack = self.request("hello", timeout=timeout, vehicle_id=self.vehicle_id, role=self.role, client_name=client_name, **self._token_field())
                if ack.get("type") != "hello_ack":
                    raise AwsimError("unexpected hello response: %r" % ack)
                self._set_hello(ack)
                return ack
            except (SessionBusyError, ConnectionClosedError, OSError) as exc:  # OSError covers refused/reset and TimeoutError
                self.close()
                last_error = exc
                if attempt + 1 < retry_attempts:
                    time.sleep(retry_interval)
            except Exception:
                self.close()
                raise
        raise last_error or AwsimError("connection attempts exhausted")

    def _set_hello(self, ack):
        self.hello = ack
        self.session_id, self.episode_id = ack.get("session_id"), ack.get("episode_id")


class AdminClient(BaseClient):
    def __init__(self, host="127.0.0.1", base_port=50051, request_timeout=5.0, token=None):
        super().__init__(host, base_port, request_timeout, token)
        self.base_port = base_port

    def connect(self, retry_attempts=1, retry_interval=0.5, client_name="python-admin", timeout=None):
        last_error = None
        for attempt in range(retry_attempts):
            try:
                self._open()
                ack = self.request("hello", timeout=timeout, client_name=client_name, role="admin", **self._token_field())
                if ack.get("type") != "hello_ack":
                    raise AwsimError("unexpected hello response: %r" % ack)
                self.hello = ack
                self.session_id, self.episode_id = ack.get("session_id"), ack.get("episode_id")
                return ack
            except (SessionBusyError, ConnectionClosedError, OSError) as exc:  # OSError covers refused/reset and TimeoutError
                self.close()
                last_error = exc
                if attempt + 1 < retry_attempts:
                    time.sleep(retry_interval)
            except Exception:
                self.close()
                raise
        raise last_error or AwsimError("connection attempts exhausted")

    def get_state(self):
        return self.request("get_state")

    def _operation(self, kind, timeout=120.0):
        ack = self.request(kind)
        if ack.get("type") == "op_ack" and ack.get("status") == "accepted":
            return self.wait_for("op_done", timeout, ack.get("request_id"))  # skip other operations' op_done
        return ack

    def start(self, timeout=120.0):
        return self._operation("start", timeout)

    def reset(self, timeout=30.0):
        result = self._operation("reset", timeout)
        if result.get("status") == "completed":
            self.episode_id = result.get("episode_id")
        return result
