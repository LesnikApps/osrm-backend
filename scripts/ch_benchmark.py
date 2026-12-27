#!/usr/bin/env python3
"""Compare single-worker CH mmap binaries on the same graph and HTTP requests."""

import argparse
import hashlib
import http.client
import json
import math
import os
from pathlib import Path
import random
import socket
import statistics
import subprocess
import time


def workloads(points):
    coords = ";".join(points)
    table = f"/table/v1/foot/{coords}?skip_waypoints=true"
    duration = f"{table}&annotations=duration"
    distance = f"{table}&annotations=duration,distance"
    trip = "/trip/v1/foot/" + ";".join(points[:9]) + "?order_only=true"
    fixed_trip = (
        "/trip/v1/foot/" + ";".join(points[:15]) +
        "?order_only=true&roundtrip=false&source=first&destination=last"
    )
    compact = "?compact=true&navigation_stress=true&overview=full&geometries=polyline6"
    route = "/route/v1/foot/" + ";".join(points[-4:]) + compact
    pair = "/route/v1/foot/" + ";".join(points[:2]) + compact + "&smart_snap=initial_pair"
    last = "/route/v1/foot/" + ";".join(points[:12]) + compact + "&smart_snap=last_waypoint"
    nearest = f"/nearest/v1/foot/{points[0]}?number=5"
    return {"duration": [duration], "distance": [distance], "trip": [trip], "nearest": [nearest],
            "route": [route], "mixed": [duration, trip, distance, route],
            "smart_pair": [pair], "smart_last": [last], "trip_fixed": [fixed_trip],
            "client": [route, pair, last, fixed_trip]}


def proc_fields(path, *fields):
    result = {}
    for line in path.read_text().splitlines():
        name, _, value = line.partition(":")
        if name in fields:
            result[name] = int(value.split()[0])
    return [result[field] for field in fields]


def pss(proc):
    return proc_fields(proc / "smaps_rollup", "Pss_Anon", "Pss_File")


def cpu_time(proc):
    # The process name in parentheses can contain spaces.
    stat = (proc / "stat").read_text().rsplit(")", 1)[1].split()
    return (int(stat[11]) + int(stat[12])) / os.sysconf("SC_CLK_TCK")


def request(connection, path):
    connection.request("GET", path, headers={"Accept-Encoding": "identity"})
    response = connection.getresponse()
    body = response.read()
    if response.status != 200:
        raise RuntimeError(f"{response.status} for {path}: {body[:200]!r}")
    return body


def run(args, binary, samples):
    prefix = [] if args.server_cpu is None else ["taskset", "-c", str(args.server_cpu)]
    with socket.socket() as listener:
        listener.bind(("127.0.0.1", 0))
        port = listener.getsockname()[1]
    command = prefix + [str(binary.resolve()), "--algorithm", "CH", "--mmap=1", "--threads=1"]
    if getattr(args, "no_guidance", False):
        command.append("--disable-feature-dataset=GUIDANCE_DETAILS")
    command.extend(["--verbosity=WARNING", "--ip", "127.0.0.1", "--port", str(port),
                    str(args.dataset)])
    server = subprocess.Popen(command)
    proc = Path(f"/proc/{server.pid}")
    connection = http.client.HTTPConnection("127.0.0.1", port, timeout=30)
    try:
        started = time.perf_counter()
        while True:
            try:
                connection.connect()
                break
            except ConnectionRefusedError:
                if server.poll() is not None or time.perf_counter() - started > 30:
                    raise
                time.sleep(0.005)
        startup_ms = (time.perf_counter() - started) * 1000
        startup_pss = pss(proc)
        for i in range(args.warmup):
            for path in samples[i % len(samples)]:
                request(connection, path)

        initial_cpu = cpu_time(proc)
        latency = []
        digest = hashlib.sha256()
        for i in range(args.requests):
            for path in samples[i % len(samples)]:
                before = time.perf_counter_ns()
                body = request(connection, path)
                latency.append((time.perf_counter_ns() - before) / 1e6)
                digest.update(hashlib.sha256(body).digest())
        cpu_seconds = cpu_time(proc) - initial_cpu
        anon_pss, file_pss = pss(proc)
        peak_rss, = proc_fields(proc / "status", "VmHWM")
        latency.sort()
        return {
            "requests": len(latency),
            "cpu_seconds": round(cpu_seconds, 3),
            "peak_rss_kib": peak_rss,
            "anon_pss_kib": anon_pss,
            "file_pss_kib": file_pss,
            "startup_ms": round(startup_ms, 3),
            "startup_anon_pss_kib": startup_pss[0],
            "startup_file_pss_kib": startup_pss[1],
            "p50_ms": round(statistics.median(latency), 3),
            "p95_ms": round(latency[math.ceil(len(latency) * 0.95) - 1], 3),
            "response_sha256": digest.hexdigest(),
        }
    finally:
        connection.close()
        server.terminate()
        server.wait(timeout=10)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset", type=Path)
    parser.add_argument("binaries", type=Path, nargs="+")
    parser.add_argument("--no-guidance", action="store_true", help="Disable GUIDANCE_DETAILS")
    parser.add_argument("--center", type=float, nargs=2, metavar=("LON", "LAT"), required=True)
    parser.add_argument("--spread", type=float, default=0.075, help="Coordinate spread in degrees")
    parser.add_argument("--points", type=int, default=80, choices=range(9, 101), metavar="9..100")
    parser.add_argument("--rounds", type=int, default=3)
    parser.add_argument("--requests", type=int, default=150, help="Iterations per workload")
    parser.add_argument("--samples", type=int, default=1,
                        help="Cycle through this many deterministic coordinate sets")
    parser.add_argument("--warmup", type=int, default=8)
    parser.add_argument("--server-cpu", type=int)
    parser.add_argument("--workload", action="append",
                        choices=("duration", "distance", "trip", "route", "mixed", "nearest",
                                 "smart_pair", "smart_last", "trip_fixed", "client"))
    args = parser.parse_args()
    if args.rounds < 1 or args.requests < 1 or args.warmup < 0:
        parser.error("rounds and requests must be positive and warmup must be nonnegative")

    if not 1 <= args.samples <= args.requests:
        parser.error("samples must be between 1 and requests")

    randomizer = random.Random(191)
    paths_by_workload = {}
    for _ in range(args.samples):
        points = [
            ",".join(f"{value + randomizer.uniform(-args.spread, args.spread):.6f}"
                     for value in args.center)
            for _ in range(args.points)
        ]
        for name, paths in workloads(points).items():
            paths_by_workload.setdefault(name, []).append(paths)
    expected = {}
    workloads_to_run = args.workload or [
        name for name in paths_by_workload if name not in ("nearest", "client")
    ]
    for round_index in range(args.rounds):
        offset = round_index % len(args.binaries)
        binaries = args.binaries[offset:] + args.binaries[:offset]
        for workload in workloads_to_run:
            for binary in binaries:
                result = run(args, binary, paths_by_workload[workload])
                digest = result["response_sha256"]
                if digest != expected.setdefault(workload, digest):
                    raise RuntimeError(f"{binary} changed the {workload} HTTP response")
                print(json.dumps({"binary": str(binary), "round": round_index + 1,
                                  "workload": workload, **result}), flush=True)


if __name__ == "__main__":
    main()
