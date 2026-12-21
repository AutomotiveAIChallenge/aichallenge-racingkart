"""Command line tools for the AWSIM Agent API."""
import argparse
import json
import os
import time

from .client import AdminClient
from .launcher import _read_pid, awsim_status, launch, stop_awsim


def main(argv=None):
    parser = argparse.ArgumentParser(prog="aic-awsim")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--base-port", type=int, default=50051)
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("check", help="connect, run hello and print state")
    sub.add_parser("state", help="print race state")
    run = sub.add_parser("launch", help="launch AWSIM and stop it on Ctrl+C")
    for flag, kwargs in (("--executable", {}), ("--vehicles", {"type": int, "default": 1}),
                         ("--npcs", {"type": int, "default": 0}),
                         ("--start-mode", {"choices": ("off", "sync", "count"), "default": "sync"}),
                         ("--laps", {"type": int}), ("--timeout", {"type": float}),
                         ("--camera", {}), ("--lidar", {}), ("--ready-timeout", {"type": float, "default": 120}),
                         ("--display", {}), ("--log-file", {})):
        run.add_argument(flag, **kwargs)
    run.add_argument("--ros2", action="store_true")
    run.add_argument("--manual-mode", action="store_true")
    run.add_argument("--fullscreen", action="store_true")
    run.add_argument("--sound", choices=("on", "off"))
    run.add_argument("--window", nargs=2, type=int, default=(1280, 720), metavar=("WIDTH", "HEIGHT"))
    run.add_argument("extra_args", nargs=argparse.REMAINDER, help="raw AWSIM arguments after --")
    sub.add_parser("stop", help="stop AWSIM started by this launcher")
    sub.add_parser("status", help="show launcher process status")
    web = sub.add_parser("web", help="serve a WebGL build and relay its Agent API to local TCP")
    web.add_argument("--build", default="Build/WebGL")
    web.add_argument("--http-host", default="127.0.0.1")
    web.add_argument("--http-port", type=int, default=8080)
    bridge = sub.add_parser("ros2-bridge", help="republish Agent API as AWSIM ROS 2 topics")
    bridge.add_argument("--vehicle", type=int, default=1)
    bridge.add_argument("--ros2-base-domain", type=int, default=1)
    bridge.add_argument("--steer-source", choices=("ackermann", "actuation"), default="ackermann")
    web_bridge = sub.add_parser("web-bridge", help="relay a browser AWSIM and bridge all its vehicles to ROS 2")
    web_bridge.add_argument("--relay-port", type=int, default=50050)
    web_bridge.add_argument("--allow-origin", action="append", metavar="ORIGIN",
                            default=[o.strip() for o in os.environ.get("AIC_AWSIM_ALLOW_ORIGINS", "").split(",") if o.strip()],
                            help="also accept a page hosted at ORIGIN, e.g. https://dev.aichallenge-board.jsae.or.jp "
                                 "(repeatable; default from AIC_AWSIM_ALLOW_ORIGINS, comma-separated)")
    web_bridge.add_argument("awsim_args", nargs=argparse.REMAINDER, help="AWSIM arguments for the browser after --")
    args = parser.parse_args(argv)
    if args.command == "ros2-bridge":
        from .ros2_bridge import run as run_bridge
        run_bridge(host=args.host, base_port=args.base_port, vehicle_ids=(args.vehicle,),
                   base_domain=args.ros2_base_domain, steer_source=args.steer_source)
        return 0
    if args.command == "web-bridge":
        from .web_bridge import run as run_web_bridge
        awsim_args = args.awsim_args[1:] if args.awsim_args[:1] == ["--"] else args.awsim_args
        run_web_bridge(awsim_args, args.relay_port, args.base_port, args.allow_origin)
        return 0
    if args.command == "web":
        from .web import run as run_web
        run_web(args.build, args.http_host, args.http_port, args.base_port)
        return 0
    if args.command == "launch":
        extra = args.extra_args[1:] if args.extra_args and args.extra_args[0] == "--" else args.extra_args
        options = vars(args).copy()
        options.pop("command")
        options.pop("host")
        options["extra_args"] = extra
        options["sound"] = None if options["sound"] is None else options["sound"] == "on"
        options["window"] = tuple(options["window"])
        proc = launch(**options)
        try:
            proc.__enter__()
            print("AWSIM ready (pid=%d)" % proc.process.pid)
            while proc.is_running:
                time.sleep(0.5)
        except KeyboardInterrupt:
            pass
        finally:
            proc.close()
        return 0
    if args.command == "stop":
        return 0 if stop_awsim(args.base_port) else 1
    if args.command == "status":
        print(json.dumps(awsim_status(args.base_port), ensure_ascii=False, indent=2))
        return 0
    client = AdminClient(args.host, args.base_port, token=(_read_pid(args.base_port) or {}).get("token"))
    try:
        hello = client.connect()
        print(json.dumps({"hello": hello, "state": client.get_state()}, ensure_ascii=False, indent=2))
    finally:
        client.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
