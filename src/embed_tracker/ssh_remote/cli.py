"""Local PC CLI (`embed-tracker`) controlling lan-pi over SSH."""

import argparse
import json
from embed_tracker.bench.report import compare_runs, summarize_run
from embed_tracker.ssh_remote.client import RemotePiClient


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="embed-tracker")
    parser.add_argument("--host", default="lan-pi")
    parser.add_argument("--remote-dir", default="~/embed-tracker")
    sub = parser.add_subparsers(dest="command", required=True)

    p_dep = sub.add_parser("deploy")
    p_dep.add_argument("--local-dir", default=".")

    p_servo = sub.add_parser("servo")
    servo_sub = p_servo.add_subparsers(dest="servo_cmd", required=True)
    p_set = servo_sub.add_parser("set")
    p_set.add_argument("pan", type=float)
    p_set.add_argument("tilt", type=float)
    p_move = servo_sub.add_parser("move")
    p_move.add_argument("pan", type=float)
    p_move.add_argument("tilt", type=float)
    p_move.add_argument("--duration", type=float, default=0.5)
    servo_sub.add_parser("center")
    servo_sub.add_parser("sweep")
    servo_sub.add_parser("release")
    servo_sub.add_parser("status")

    p_cal = sub.add_parser("calibrate")
    p_cal.add_argument("--points-json", required=True)
    p_cal.add_argument("--out-config", default="configs/optimized.json")

    p_track = sub.add_parser("track")
    p_track.add_argument("--config", default="configs/baseline.json")
    p_track.add_argument("--armed", action="store_true")
    p_track.add_argument("--duration", type=float, default=None)
    p_track.add_argument("--out", default="results/latest.jsonl")
    p_track.add_argument("--preview", action="store_true")
    p_track.add_argument("--preview-port", type=int, default=8088)

    p_bench = sub.add_parser("bench")
    p_bench.add_argument("run_a")
    p_bench.add_argument("--compare", default=None)

    args = parser.parse_args(argv)
    client = RemotePiClient(host=args.host, remote_dir=args.remote_dir)

    if args.command == "deploy":
        client.deploy(args.local_dir)
        print("deployed")
        return 0
    if args.command == "servo":
        if args.servo_cmd == "set":
            print(client.servo_set(args.pan, args.tilt))
        elif args.servo_cmd == "move":
            print(client.servo_move(args.pan, args.tilt, duration=args.duration))
        elif args.servo_cmd == "center":
            print(client.servo_center())
        elif args.servo_cmd == "sweep":
            print(client.servo_sweep())
        elif args.servo_cmd == "release":
            print(client.servo_release())
        elif args.servo_cmd == "status":
            print(client.servo_status())
        return 0
    if args.command == "calibrate":
        print(client.calibrate(args.points_json, out_config_rel=args.out_config))
        return 0
    if args.command == "track":
        if args.preview:
            print("Preview tunnel:", " ".join(client.preview_tunnel_cmd(args.preview_port)))
        print(
            client.track(
                config_rel=args.config,
                armed=args.armed,
                duration_s=args.duration,
                local_metrics_out=args.out,
                preview=args.preview,
                preview_port=args.preview_port,
            )
        )
        return 0
    if args.command == "bench":
        if args.compare:
            print(compare_runs(args.run_a, args.compare))
        else:
            print(json.dumps(summarize_run(args.run_a), indent=2))
        return 0
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
