"""Stand in for AWSIM.x86_64 when AWSIM runs in a browser: relay its Agent API and republish it as ROS 2."""
import asyncio
import os
import signal
import threading

from .web import WebRelay


def _value(args, flag, default):
    """Last-wins value of `--flag value` or `--flag=value`, as AWSIM parses it."""
    found = default
    for i, arg in enumerate(args):
        if arg == flag and i + 1 < len(args):
            found = args[i + 1]
        elif arg.startswith(flag + "="):
            found = arg.split("=", 1)[1]
    return found


def _interrupt(signum, frame):
    raise KeyboardInterrupt


def _serve(relay, port):
    try:
        asyncio.run(relay.serve_forever("127.0.0.1", port))
    except OSError as error:  # e.g. the port is in use: without the relay the page can never connect
        print("[web-bridge] cannot serve the relay on 127.0.0.1:%d: %s" % (port, error), flush=True)
        os._exit(1)  # this is not the main thread


def run(awsim_args, relay_port=50050, base_port=50051, allow_origins=()):
    signal.signal(signal.SIGTERM, _interrupt)  # docker stop; this runs as the container's main process
    vehicles = max(1, min(4, int(_value(awsim_args, "--vehicles", "1"))))
    base_domain = int(_value(awsim_args, "--ros2-base-domain", "1"))
    steer_source = "actuation" if _value(awsim_args, "--steer-source", "ackermann") == "actuation" else "ackermann"
    relay = WebRelay(None, base_port, list(awsim_args) + ["--ros2", "off", "--agent-api", "on", "--agent-api-port", str(base_port)],
                     allow_origins)
    threading.Thread(target=_serve, args=(relay, relay_port), daemon=True).start()
    print("[web-bridge] relay ws://127.0.0.1:%d for %d vehicle(s); open the page with ?agent-api-relay=ws://127.0.0.1:%d"
          % (relay_port, vehicles, relay_port), flush=True)
    if relay.allow_origins:
        print("[web-bridge] also accepting pages from %s" % ", ".join(sorted(relay.allow_origins)), flush=True)
    from .ros2_bridge import run as run_bridge
    run_bridge(base_port=base_port, vehicle_ids=tuple(range(1, vehicles + 1)), base_domain=base_domain,
               steer_source=steer_source, endpoint_open=relay.listening.__contains__)
