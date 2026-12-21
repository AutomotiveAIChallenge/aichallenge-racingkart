"""Launch and manage an AWSIM player process."""
import json
import os
from pathlib import Path
import secrets
import signal
import subprocess
import sys
import tempfile
import time
import warnings

from .client import AdminClient, AwsimError


def _pid_path(base_port):
    return Path(tempfile.gettempdir()) / "aic_awsim" / ("awsim-%s.json" % base_port)


def _resolve_executable(executable):
    value = executable or os.environ.get("AWSIM_PATH")
    if not value:
        raise FileNotFoundError("AWSIM executable is required; pass executable= or set AWSIM_PATH")
    path = Path(value).expanduser()
    if path.is_dir():
        names = ("AWSIM.exe", "AWSIM.x86_64") if os.name == "nt" else ("AWSIM.x86_64", "AWSIM.exe")
        path = next((path / name for name in names if (path / name).is_file()), path / names[0])
    if not path.is_file():
        raise FileNotFoundError("AWSIM executable not found: %s" % path)
    return path.resolve()


def _build_args(executable, vehicles=1, npcs=0, ros2=False, start_mode="sync", base_port=50051,
                manual_mode=False, laps=None, timeout=None, camera=None, lidar=None, sound=None,
                window=(1280, 720), fullscreen=False, extra_args=()):
    if vehicles != 1:
        raise ValueError("vehicles must be 1: Agent API supports single-vehicle races only")
    if start_mode not in ("off", "sync", "count"):
        raise ValueError("start_mode must be off, sync, or count")
    if not 1 <= base_port <= 65531:  # AWSIM falls back to 50051 above 65531 (AgentApiSettings.cs)
        raise ValueError("base_port must be between 1 and 65531")
    args = [str(executable), "--vehicles", str(vehicles), "--npcs", str(npcs),
            "--ros2", "on" if ros2 else "off", "--start-mode", start_mode,
            "--agent-api", "on", "--agent-api-port", str(base_port)]
    if manual_mode:
        args.extend(("--manual-mode", "true"))
    for flag, value in (("--laps", laps), ("--timeout", timeout), ("--camera", camera), ("--lidar", lidar)):
        if value is not None:
            args.extend((flag, str(value)))
    if sound is not None:
        args.extend(("--sound", "on" if sound else "off"))
    args.extend(("-screen-width", str(window[0]), "-screen-height", str(window[1]),
                 "-screen-fullscreen", "1" if fullscreen else "0"))
    args.extend(str(arg) for arg in extra_args)
    return args


def _alive(pid):
    try:
        pid = int(pid)
        if pid <= 0:
            return False
        if os.name == "nt":
            return _alive_windows(pid)
        os.kill(pid, 0)
        return True
    except (OSError, ValueError, TypeError):
        return False


def _alive_windows(pid):
    # os.kill(pid, 0) sends CTRL_C_EVENT on Windows, so query the process handle instead.
    import ctypes
    from ctypes import wintypes
    kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
    kernel32.OpenProcess.restype = wintypes.HANDLE
    kernel32.OpenProcess.argtypes = (wintypes.DWORD, wintypes.BOOL, wintypes.DWORD)
    kernel32.GetExitCodeProcess.argtypes = (wintypes.HANDLE, ctypes.POINTER(wintypes.DWORD))
    kernel32.CloseHandle.argtypes = (wintypes.HANDLE,)
    handle = kernel32.OpenProcess(0x1000, False, pid)  # PROCESS_QUERY_LIMITED_INFORMATION
    if not handle:
        return False
    try:
        code = wintypes.DWORD()
        return bool(kernel32.GetExitCodeProcess(handle, ctypes.byref(code))) and code.value == 259  # STILL_ACTIVE
    finally:
        kernel32.CloseHandle(handle)


def _is_awsim_process(pid):
    """Best effort: True when the pid's name/cmdline looks like AWSIM; unknown platforms return True."""
    try:
        if sys.platform.startswith("linux"):
            raw = Path("/proc/%d/cmdline" % int(pid)).read_bytes()
            exe = raw.split(b"\0")[0].decode("utf-8", "replace")
            return "awsim" in os.path.basename(exe.replace("\\", "/")).lower()
        if os.name == "nt":
            out = subprocess.run(["tasklist", "/FI", "PID eq %d" % int(pid), "/FO", "CSV", "/NH"],
                                 capture_output=True, text=True, timeout=5).stdout
            return "awsim" in out.lower()
    except (OSError, ValueError, subprocess.SubprocessError):
        return False
    return True


def _read_pid(base_port):
    path = _pid_path(base_port)
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    if not _alive(data.get("pid")):
        try:
            path.unlink()
        except OSError:
            pass
        return None
    return data


def _write_pid(base_port, data):
    path = _pid_path(base_port)
    path.parent.mkdir(parents=True, exist_ok=True)
    fd = os.open(str(path), os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)  # holds the API token
    with os.fdopen(fd, "w", encoding="utf-8") as stream:
        stream.write(json.dumps(data, ensure_ascii=False, indent=2))
    try:
        os.chmod(str(path), 0o600)  # os.open mode is ignored for an existing file
    except OSError:
        pass


class AlreadyRunningError(AwsimError):
    """Raised when an AWSIM process already owns the requested port."""


class AwsimProcess:
    def __init__(self, executable, vehicles=1, npcs=0, ros2=False, start_mode="sync", base_port=50051,
                 extra_args=(), log_file=None, window=(1280, 720), ready_timeout=120,
                 manual_mode=False, laps=None, timeout=None, camera=None, lidar=None, sound=None,
                 fullscreen=False, display=None):
        self.executable = _resolve_executable(executable)
        self.vehicles, self.npcs, self.ros2 = vehicles, npcs, ros2
        self.start_mode, self.base_port = start_mode, base_port
        self.extra_args, self.window, self.ready_timeout = tuple(extra_args), window, ready_timeout
        self.manual_mode, self.laps, self.timeout = manual_mode, laps, timeout
        self.camera, self.lidar, self.sound = camera, lidar, sound
        self.fullscreen, self.display = fullscreen, display
        self.log_file = str(log_file or (Path(tempfile.gettempdir()) / "aic_awsim" / ("awsim-%s.log" % base_port)))
        self.process = self.admin = None
        self._log = None

    def __enter__(self):
        if _read_pid(self.base_port):
            raise AlreadyRunningError("AWSIM already running on port %s; use stop_awsim(base_port=%s) first" %
                                      (self.base_port, self.base_port))
        if sys.platform.startswith("linux") and not self.display and not os.environ.get("DISPLAY"):
            warnings.warn("DISPLAY is unset; AWSIM may not create a usable window", RuntimeWarning)
        args = _build_args(self.executable, self.vehicles, self.npcs, self.ros2, self.start_mode,
                           self.base_port, self.manual_mode, self.laps, self.timeout, self.camera,
                           self.lidar, self.sound, self.window, self.fullscreen, self.extra_args)
        env = os.environ.copy()
        self.token = env.get("AWSIM_AGENT_API_TOKEN") or secrets.token_urlsafe(32)
        env["AWSIM_AGENT_API_TOKEN"] = self.token  # via env, not argv, so it stays out of the process list
        if sys.platform.startswith("linux") and self.display:
            env["DISPLAY"] = self.display
        Path(self.log_file).parent.mkdir(parents=True, exist_ok=True)
        self._log = open(self.log_file, "a", encoding="utf-8")
        # Detach from the caller's process group so a Jupyter kernel shutdown does not kill AWSIM.
        detach = {"creationflags": subprocess.CREATE_NEW_PROCESS_GROUP | subprocess.DETACHED_PROCESS} if os.name == "nt" else {"start_new_session": True}
        self.process = subprocess.Popen(args, stdout=self._log, stderr=self._log, env=env, **detach)
        _write_pid(self.base_port, {"pid": self.process.pid, "executable": str(self.executable),
                                    "args": args, "log_file": self.log_file, "started_at": time.time(),
                                    "token": self.token})
        deadline = time.monotonic() + self.ready_timeout
        last_error = None
        try:
            while time.monotonic() < deadline:
                if self.process.poll() is not None:
                    raise AwsimError("AWSIM exited during startup (code %s). Log tail:\n%s" %
                                     (self.process.returncode, self.log_tail(10)))
                try:
                    self.admin = AdminClient(base_port=self.base_port, request_timeout=1.0, token=self.token)
                    self.admin.connect(timeout=1.0)
                    ready = self.admin.get_state().get("ready")
                    self.admin.close()
                    self.admin = None
                    if ready:
                        return self
                except (OSError, TimeoutError, AwsimError) as exc:
                    last_error = exc
                    if self.admin:
                        self.admin.close()
                        self.admin = None
                time.sleep(0.25)
            raise TimeoutError("AWSIM did not report ready within %.1f seconds%s. Log tail:\n%s" %
                               (self.ready_timeout, ": %s" % last_error if last_error else "", self.log_tail(10)))
        except Exception:
            self.close()
            raise

    @property
    def is_running(self):
        return self.process is not None and self.process.poll() is None

    def log_tail(self, n=20):
        try:
            with open(self.log_file, "r", encoding="utf-8", errors="replace") as stream:
                return "".join(stream.readlines()[-max(0, n):])
        except OSError:
            return ""

    def stop(self):
        self.close()

    def close(self):
        if self.admin:
            self.admin.close()
            self.admin = None
        if self.process and self.process.poll() is None:
            self.process.terminate()
            try:
                self.process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
        data = _read_pid(self.base_port)
        if data and self.process and data.get("pid") == self.process.pid:
            try:
                _pid_path(self.base_port).unlink()
            except OSError:
                pass
        if self._log:
            self._log.close()
            self._log = None

    def __exit__(self, exc_type, exc, tb):
        self.close()
        return False


def _make_process(executable=None, vehicles=1, npcs=0, ros2=False, start_mode="sync", base_port=50051,
                  manual_mode=False, laps=None, timeout=None, camera=None, lidar=None, sound=None,
                  window=(1280, 720), fullscreen=False, display=None, extra_args=(), log_file=None,
                  ready_timeout=120):
    return AwsimProcess(executable, vehicles, npcs, ros2, start_mode, base_port, extra_args, log_file,
                        window, ready_timeout, manual_mode, laps, timeout, camera, lidar, sound, fullscreen, display)


def launch(executable=None, vehicles=1, npcs=0, ros2=False, start_mode="sync", base_port=50051,
           extra_args=(), log_file=None, window=(1280, 720), ready_timeout=120,
           manual_mode=False, laps=None, timeout=None, camera=None, lidar=None, sound=None,
           fullscreen=False, display=None):
    """Create a context-managed player (use ``with launch(...)``).

    Options map to ``--vehicles``, ``--npcs``, ``--ros2``, ``--start-mode``,
    ``--agent-api-port``, ``--manual-mode true``, ``--laps``, ``--timeout``,
    ``--camera``, ``--lidar``, ``--sound on|off``, and Unity's
    ``-screen-width/-screen-height/-screen-fullscreen``. ``display`` sets the
    child DISPLAY environment on Linux; ``extra_args`` appends raw CLI tokens.
    ``None`` for laps/timeout/camera/lidar/sound omits that option.
    """
    return _make_process(executable, vehicles, npcs, ros2, start_mode, base_port, manual_mode,
                         laps, timeout, camera, lidar, sound, window, fullscreen, display,
                         extra_args, log_file, ready_timeout)


def start_awsim(**kwargs):
    """Start AWSIM and return after its management API reports ready."""
    proc = _make_process(**kwargs)
    proc.__enter__()
    return proc


def stop_awsim(base_port=50051, timeout=10):
    """Stop the process recorded for ``base_port``; return whether it was running."""
    data = _read_pid(base_port)
    if not data:
        return False
    pid = int(data["pid"])
    if not _is_awsim_process(pid):
        _pid_path(base_port).unlink(missing_ok=True)  # stale pid file; pid was reused
        return False
    try:
        os.kill(pid, signal.SIGTERM)
    except OSError:
        pass
    deadline = time.monotonic() + timeout
    while _alive(pid) and time.monotonic() < deadline:
        time.sleep(0.1)
    if _alive(pid):
        try:
            os.kill(pid, signal.SIGKILL if os.name != "nt" else signal.SIGTERM)
        except OSError:
            pass
        kill_deadline = time.monotonic() + 2
        while _alive(pid) and time.monotonic() < kill_deadline:
            time.sleep(0.1)
    _pid_path(base_port).unlink(missing_ok=True)
    return True


def awsim_status(base_port=50051):
    """Return local process metadata and management API state when reachable."""
    data = _read_pid(base_port)
    result = {"running": bool(data), "pid": None, "executable": None, "args": None,
              "log_file": None, "started_at": None, "ready": None}
    if not data:
        return result
    result.update(data)
    result["running"] = True
    try:
        client = AdminClient(base_port=base_port, request_timeout=0.5, token=data.get("token"))
        try:
            client.connect(retry_attempts=6, retry_interval=0.5, timeout=1.0)
            state = client.get_state()
        finally:
            client.close()
        result["ready"] = state.get("ready")
        result["race_state"] = state.get("race_state")
        result["vehicles"] = state.get("vehicles")
    except (OSError, TimeoutError, AwsimError):
        pass
    return result
