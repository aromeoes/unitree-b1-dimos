#!/usr/bin/env python3
"""The B1 bus hub, for running the app's own Desktop on a machine shared with other DimOS runs (Tulipulation's idea).

DimOS RPC keys are `dimos/rpc/<Module>/<method>` for every run, and DimOS sessions find each other by multicast
scouting on the loopback, so two runs on one machine answer each other's RPCs. The B1's DimOS processes (its Desktop's
dimos gateway and every blueprint it launches) scout on a private multicast group (ZENOH_SCOUT_ADDR, set by
desktop/run.sh). Desktop's own zenoh session cannot move to another group, so this process holds two unlinked sessions:
  inside:  a peer on the private group, linked to the DimOS processes
  outside: a router on a loopback TCP port that only Desktop dials (config.yaml `zenoh.connect`)
and copies publications between them: the B1 domains (dimos-domains/b1-*) both ways and the dimos gateway's events
(<namespace>/dimos/**) toward Desktop. Queries are never copied, so no RPC crosses.

Not needed on a machine with one DimOS run (the friend's Mac): there Desktop sees the run directly.
  zenoh_hub.py <listen tcp port> <scout group ip:port> [zenoh namespace]
"""

from __future__ import annotations

import json
import signal
import sys
import time

import zenoh

#: Not copied toward Desktop: large and no page shows them (the page draws color_image_jpeg).
SKIP_OUT = ("/color_image/sensor_msgs.Image", "/odometry/nav_msgs.Odometry", "/tf/tf2_msgs.TFMessage")
DOMAINS = "dimos-domains/b1-$*/**"


def main() -> int:
    port, scout = sys.argv[1], sys.argv[2]
    namespace = sys.argv[3] if len(sys.argv) > 3 else ""
    inside_config = zenoh.Config()
    inside_config.insert_json5("mode", '"peer"')
    inside_config.insert_json5("scouting/multicast/enabled", "true")
    inside_config.insert_json5("scouting/multicast/address", json.dumps(scout))
    inside_config.insert_json5("scouting/multicast/interface", '"lo"')
    inside_config.insert_json5("scouting/gossip/enabled", "false")
    inside_config.insert_json5("listen/endpoints", json.dumps(["tcp/127.0.0.1:0"]))
    inside = zenoh.open(inside_config)
    outside_config = zenoh.Config()
    outside_config.insert_json5("mode", '"router"')
    outside_config.insert_json5("listen/endpoints", json.dumps([f"tcp/127.0.0.1:{port}"]))
    outside_config.insert_json5("scouting/multicast/enabled", "false")
    outside_config.insert_json5("scouting/gossip/enabled", "false")
    outside = zenoh.open(outside_config)
    counts = {"out": 0, "in": 0}
    remote = zenoh.Locality.REMOTE  # never copy what this process itself published

    def to_desktop(sample: zenoh.Sample) -> None:
        key = str(sample.key_expr)
        if key.endswith(SKIP_OUT):
            return
        outside.put(key, sample.payload, encoding=sample.encoding, attachment=sample.attachment,
                    congestion_control=zenoh.CongestionControl.DROP)  # fmt: skip
        counts["out"] += 1

    def to_dimos(sample: zenoh.Sample) -> None:
        inside.put(str(sample.key_expr), sample.payload, encoding=sample.encoding, attachment=sample.attachment)
        counts["in"] += 1

    keep = [
        inside.declare_subscriber(DOMAINS, to_desktop, allowed_origin=remote),
        outside.declare_subscriber(DOMAINS, to_dimos, allowed_origin=remote),
    ]
    if namespace:
        keep.append(inside.declare_subscriber(f"{namespace}/dimos/**", to_desktop, allowed_origin=remote))
    print(f"b1 hub: tcp/127.0.0.1:{port} <-> scout {scout} namespace {namespace or '-'}", flush=True)
    running = True

    def stop(*_: object) -> None:
        nonlocal running
        running = False

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    last = time.monotonic()
    while running:
        time.sleep(0.5)
        if time.monotonic() - last > 60:
            print(f"b1 hub: out {counts['out']} in {counts['in']}", flush=True)
            last = time.monotonic()
    del keep
    inside.close()
    outside.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
