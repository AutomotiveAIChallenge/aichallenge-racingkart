"""Convenience operations for race administration."""
import time
from .client import AdminClient


def get_state(admin=None, host="127.0.0.1", base_port=50051):
    if admin is not None:
        return admin.get_state()
    with AdminClient(host, base_port) as client:
        return client.get_state()


def ensure_running(admin=None, host="127.0.0.1", base_port=50051, timeout=60.0):
    own = admin is None
    client = AdminClient(host, base_port) if own else admin
    if own:
        client.connect()
    deadline = time.monotonic() + timeout
    try:
        sent = False
        while time.monotonic() < deadline:
            state = client.get_state()
            if state.get("ready") and state.get("race_state") == "running":
                return state
            # Start only once the scene is ready; an earlier start is rejected as not_ready.
            if not sent and state.get("ready"):
                ack = client.request("start", timeout=max(0.1, min(5.0, deadline-time.monotonic())))
                sent = True
                if ack.get("status") == "accepted":
                    try:
                        client.wait_for("op_done", max(0.1, deadline-time.monotonic()))
                    except TimeoutError:
                        pass
            time.sleep(min(0.25, max(0, deadline-time.monotonic())))
        raise TimeoutError("race did not become ready and running before timeout")
    finally:
        if own:
            client.close()
