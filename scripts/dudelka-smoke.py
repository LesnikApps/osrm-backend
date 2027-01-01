#!/usr/bin/env python3
"""Verify Dudelka's HTTP contract and the tools/runtime image split."""
import argparse
import json
from pathlib import Path
import struct
import subprocess
import tarfile
import tempfile
import time
from urllib.error import HTTPError
from urllib.parse import urlencode
from urllib.request import Request, urlopen

from dudelka_package import package


def docker(*args):
    return subprocess.check_output(["docker", *args], text=True).strip()


def fixture(named=True):
    nodes = [(3.000, 45.000), (3.001, 45.000), (3.002, 45.000),
             (3.001, 45.001), (3.003, 45.000), (3.000, 45.0015),
             (3.002, 45.0002), (3.020, 45.000), (3.021, 45.000),
             (3.004, 45.002), (3.012, 45.002), (3.012, 45.006), (3.004, 45.006),
             (3.006, 45.003), (3.010, 45.003), (3.010, 45.005), (3.006, 45.005),
             (3.013, 45.007)]
    lines = ['<?xml version="1.0" encoding="UTF-8"?>',
             '<osm version="0.6" generator="dudelka-smoke">']
    lines += [f'<node id="{i}" version="1" lon="{lon}" lat="{lat}"/>'
              for i, (lon, lat) in enumerate(nodes, 1)]
    for i, refs in enumerate([(1, 2, 3, 5), (2, 4), (1, 6, 7)], 10):
        lines.append(f'<way id="{i}" version="1">')
        lines += [f'<nd ref="{ref}"/>' for ref in refs]
        lines.append('<tag k="highway" v="footway"/>')
        if named:
            lines.append(f'<tag k="name" v="Test path {i}"/>')
            lines.append(f'<tag k="ref" v="FP {i}"/>')
        lines.append('</way>')
    lines += ['<way id="99" version="1"><nd ref="8"/><nd ref="9"/>',
              '<tag k="highway" v="footway"/><tag k="foot" v="no"/></way>']
    for i, refs in enumerate([(5, 10), (10, 11, 12, 13, 10), (14, 15, 16, 17, 14)], 100):
        lines.append(f'<way id="{i}" version="1">')
        lines += [f'<nd ref="{ref}"/>' for ref in refs]
        if i == 100:
            lines += ['<tag k="highway" v="footway"/>']
        lines.append('</way>')
    lines += ['<way id="103" version="1"><nd ref="12"/><nd ref="18"/>',
              '<tag k="highway" v="footway"/></way>',
              '<relation id="200" version="1">',
              '<member type="way" ref="101" role="outer"/>',
              '<member type="way" ref="102" role="inner"/>',
              '<tag k="type" v="multipolygon"/><tag k="highway" v="pedestrian"/>',
              '</relation>', '</osm>']
    return "\n".join(lines)


def request(base, service, points, **options):
    url = f"{base}/{service}/v1/foot/{points}"
    if options:
        url += "?" + urlencode(options, safe=";")
    try:
        with urlopen(url, timeout=5) as response:
            data = json.load(response)
    except HTTPError as error:
        raise AssertionError((url, error.code, error.read().decode(errors="replace"))) from error
    assert data["code"] == "Ok", (url, data)
    return data


def rejected(base, path, expected):
    try:
        with urlopen(base + path, timeout=5) as response:
            data = json.load(response)
    except HTTPError as error:
        data = json.load(error)
    assert data["code"] == expected, (path, data)


def run_smoke(tools, runtime):
    with tempfile.TemporaryDirectory() as tmp:
        (Path(tmp) / "tiny.osm").write_text(fixture(), encoding="utf-8")
        stale_names = Path(tmp) / "tiny.osrm.names"
        stale_names.write_bytes(b"old street names")
        (Path(tmp) / "foot_area.lua").write_text(
            "enable_area_meshing = true\nreturn dofile('/opt/foot.lua')\n", encoding="utf-8")
        mount = str(Path(tmp).resolve()) + ":/data"
        docker("run", "--rm", "-v", mount, tools, "osrm-extract",
               "-t", "1", "--small-component-size", "0", "-p", "/data/foot_area.lua", "/data/tiny.osm")
        assert not stale_names.exists()
        index = Path(tmp) / "tiny.osrm.fileIndex"
        before = index.read_bytes()
        magic, count, capacity, padding = struct.unpack("<8sII48s", before[:64])
        assert (magic, capacity, padding) == (b"OSRMLF01", 204, bytes(48))
        assert count and len(before) == 64 + count * 16
        index.write_bytes(bytes(80))
        rejected_index = subprocess.run(
            ["docker", "run", "--rm", "-v", mount, tools, "osrm-partition",
             "--ch-only", "-t", "1", "/data/tiny.osrm"], capture_output=True, text=True, timeout=20)
        assert rejected_index.returncode and "Invalid packed R-tree" in (
            rejected_index.stdout + rejected_index.stderr)
        index.write_bytes(before)
        docker("run", "--rm", "-v", mount, tools, "osrm-partition",
               "--ch-only", "-t", "1", "/data/tiny.osrm")
        after = index.read_bytes()
        assert before[:64] == after[:64] and len(before) == len(after)
        for offset in range(64, len(before), 16):
            first, second, u, v = struct.unpack_from("<4I", before, offset)
            a, b, x, y = struct.unpack_from("<4I", after, offset)
            assert (first >> 26, second >> 26, u, v) == (a >> 26, b >> 26, x, y)
        assert not (Path(tmp) / "tiny.osrm.partition").exists()
        assert not (Path(tmp) / "tiny.osrm.cells").exists()
        docker("run", "--rm", "-v", mount, tools, "osrm-contract",
               "-t", "1", "/data/tiny.osrm")
        metric_report = docker("run", "--rm", "-v", mount + ":ro", tools,
                               "osrm-contract", "--check-weight-duration", "/data/tiny.osrm")
        for record_type in ("Original edges", "Shortcuts", "Preprocessing turns",
                            "Query turns", "Directed segments"):
            assert record_type + " with unequal weight and duration: 0 /" in metric_report
        # 0.24 s and 0.25 s round to different costs. 3276.7 s encodes the turn sentinel.
        for values in ("0.24,0.25", "0,3276.7"):
            (Path(tmp) / "incompatible.csv").write_text(f"1,2,4,{values}\n", encoding="utf-8")
            incompatible = subprocess.run(
                ["docker", "run", "--rm", "-v", mount, tools, "osrm-contract", "-t", "1",
                 "--turn-penalty-file", "/data/incompatible.csv", "-o", "/data/incompatible",
                 "/data/tiny.osrm"], capture_output=True, text=True, timeout=20)
            assert incompatible.returncode != 0 and "identical turn weights and durations" in (
                incompatible.stdout + incompatible.stderr), (incompatible.stdout, incompatible.stderr)

        # A static build can skip the CSV lookup while keeping identical graph bytes.
        lean_lookup = Path(tmp) / "lean.osrm.turn_penalties_index"
        lean_lookup.write_bytes(b"old lookup")
        docker("run", "--rm", "-v", mount, tools, "osrm-extract", "-t", "1",
               "--small-component-size", "0", "--skip-turn-lookup", "-p", "/data/foot_area.lua",
               "-o", "/data/lean", "/data/tiny.osm")
        assert not lean_lookup.exists()
        docker("run", "--rm", "-v", mount, tools, "osrm-partition",
               "--ch-only", "-t", "1", "/data/lean.osrm")
        docker("run", "--rm", "-v", mount, tools, "osrm-contract", "-t", "1", "/data/lean.osrm")
        for suffix in ("ebg", "ebg_nodes", "edges", "fileIndex", "geometry", "hsgr", "nbg_nodes"):
            assert (Path(tmp) / f"lean.osrm.{suffix}").read_bytes() == (
                Path(tmp) / f"tiny.osrm.{suffix}").read_bytes(), suffix

        no_lookup = subprocess.run(
            ["docker", "run", "--rm", "-v", mount, tools, "osrm-contract", "-t", "1",
             "--turn-penalty-file", "/data/incompatible.csv", "/data/lean.osrm"],
            capture_output=True, text=True, timeout=20)
        assert no_lookup.returncode and "Turn penalty CSV updates require" in (
            no_lookup.stdout + no_lookup.stderr)
        query = Path(tmp) / "query"
        package(Path(tmp) / "tiny.osrm", query, guidance=True)
        mount = str(query.resolve()) + ":/data"

        nodes = query / "tiny.osrm.ebg_nodes"
        with tarfile.open(nodes) as archive:
            block_name = "/common/ebg_node_data/node_blocks5"
            blocks = archive.getmember(block_name)
            count_entry = archive.getmember(block_name + ".meta")
            count = int.from_bytes(archive.extractfile(count_entry).read(), "little")
            assert blocks.offset_data % 512 == 0
            assert blocks.size == ((count + 11) // 12) * 64
            assert archive.getmember("/common/ebg_node_data/routing_annotations").size == 2
            assert "/common/ebg_node_data/annotations" not in archive.getnames()
        for offset, value, message in (
            (blocks.offset_data + 60, b"\x01", "Invalid reserved bits or padding"),
            (count_entry.offset_data, (count + 12).to_bytes(8, "little"),
             "Invalid compact edge-based node block layout"),
        ):
            with nodes.open("r+b") as output:
                output.seek(offset)
                original = output.read(len(value))
                output.seek(offset)
                output.write(value)
            try:
                corrupt = subprocess.run(
                    ["docker", "run", "--rm", "-v", mount + ":ro", runtime, "osrm-routed",
                     "--trial=1", "/data/tiny.osrm"], capture_output=True, text=True, timeout=20)
                assert corrupt.returncode != 0 and message in (corrupt.stdout + corrupt.stderr)
            finally:
                with nodes.open("r+b") as output:
                    output.seek(offset)
                    output.write(original)

        intersections = query / "tiny.osrm.icd"
        with tarfile.open(intersections) as archive:
            prefix = "/common/intersection_bearings/"
            bitmap = archive.getmember(prefix + "navigation_junctions")
            meta = archive.getmember(bitmap.name + ".meta")
            count = int.from_bytes(archive.extractfile(meta).read(), "little")
            assert count == archive.getmember(prefix + "node_to_class_id16").size // 2
            assert bitmap.size == ((count + 63) // 64) * 8
            flags = int.from_bytes(archive.extractfile(bitmap).read(), "little")
            assert flags != 0 and flags >> count == 0
        with intersections.open("r+b") as output:
            output.seek(meta.offset_data)
            output.write((count + 1).to_bytes(8, "little"))
        try:
            corrupt = subprocess.run(
                ["docker", "run", "--rm", "-v", mount + ":ro", runtime, "osrm-routed",
                 "--trial=1", "/data/tiny.osrm"], capture_output=True, text=True, timeout=20)
            assert corrupt.returncode != 0 and "Invalid navigation junction bitmap" in (
                corrupt.stdout + corrupt.stderr)
        finally:
            with intersections.open("r+b") as output:
                output.seek(meta.offset_data)
                output.write(count.to_bytes(8, "little"))

        graph = query / "tiny.osrm.hsgr"
        with tarfile.open(graph) as archive:
            edge_name = "/ch/metrics/duration/contracted_graph/edge_array16"
            edges = archive.getmember(edge_name)
            count = int.from_bytes(archive.extractfile(edge_name + ".meta").read(), "little")
            assert edges.size == 16 * count
            assert "/ch/turn_penalty/duration" not in archive.getnames()
            assert archive.getmember("/ch/turn_data/lane_data_ids").size == 0
            assert archive.getmember("/ch/metrics/duration/exclude/0/edge_filter").size == 0
            checksum_offset = archive.getmember("/ch/connectivity_checksum").offset_data

        with graph.open("r+b") as output:
            output.seek(checksum_offset)
            original_byte = output.read(1)
            output.seek(checksum_offset)
            output.write(bytes([original_byte[0] ^ 1]))
        corrupt = subprocess.run(
            ["docker", "run", "--rm", "-v", mount + ":ro", runtime, "osrm-routed",
             "--trial=1", "/data/tiny.osrm"], capture_output=True, text=True, timeout=20)
        assert corrupt.returncode != 0 and "Connectivity checksum mismatch" in (
            corrupt.stdout + corrupt.stderr)
        with graph.open("r+b") as output:
            output.seek(checksum_offset)
            output.write(original_byte)

        # Deliberately invalid unused MLD/partition shards must not be opened by CH.
        for suffix in ("cells", "partition", "mldgr", "cell_metrics"):
            (query / ("tiny.osrm." + suffix)).write_bytes(b"unused")
        # Reject unsupported startup modes even for a valid CH dataset.
        for flags in (["--algorithm", "mld"], ["--mmap=0"],
                      ["--shared-memory=1"], ["--threads", "0"]):
            proc = subprocess.run(["docker", "run", "--rm", "-v", mount + ":ro",
                                   runtime, "osrm-routed", "--trial=1", *flags,
                                   "/data/tiny.osrm"],
                                  capture_output=True, text=True, timeout=20)
            assert proc.returncode != 0, (flags, proc.stdout, proc.stderr)
            expected = ("At least one worker thread" if flags == ["--threads", "0"]
                        else "Dudelka runtime requires")
            assert expected in proc.stderr + proc.stdout, (
                flags, expected, proc.returncode, proc.stdout, proc.stderr)
        cid = docker("run", "-d", "--publish", "127.0.0.1::5000",
                     "-v", mount + ":ro", runtime, "osrm-routed",
                     "--ip", "0.0.0.0", "/data/tiny.osrm")
        try:
            base = "http://" + docker("port", cid, "5000/tcp")
            coords = "3.000,45.000;3.003,45.000"
            options = dict(overview="full", geometries="geojson", steps="true",
                           annotations="distance,nodes,datasources", alternatives="false")
            for _ in range(60):
                try:
                    data = request(base, "route", coords, **options)
                    break
                except OSError:
                    if docker("inspect", "-f", "{{.State.Running}}", cid) != "true":
                        raise RuntimeError(docker("logs", cid))
                    time.sleep(0.5)
            else:
                raise RuntimeError("OSRM did not start: " + docker("logs", cid))
            assert "Threads: 1" in docker("logs", cid)
            route = data["routes"][0]
            assert all(waypoint["name"] == "" for waypoint in data["waypoints"])
            for leg in route["legs"]:
                assert leg["summary"] == ""
                assert all(step["name"] == "" and "ref" not in step for step in leg["steps"])
                assert all(step["mode"] == "walking" for step in leg["steps"])
            assert route["duration"] > 0 and route["distance"] > 0
            assert route["geometry"]["type"] == "LineString"
            assert len(route["geometry"]["coordinates"]) >= 2
            annotation = route["legs"][0]["annotation"]
            assert annotation["distance"] and annotation["nodes"] == [1, 2, 3, 5]
            assert set(annotation["datasources"]) == {0}
            assert annotation["metadata"]["datasource_names"] == ["lua profile"]
            assert any(len(inter["bearings"]) >= 3 for leg in route["legs"]
                       for step in leg["steps"] for inter in step["intersections"])
            hints = ";".join(w["hint"] for w in data["waypoints"])
            hinted = request(base, "route", coords, hints=hints, **options)
            assert hinted["routes"][0]["weight"] == route["weight"]
            nearest = request(base, "nearest", "3.001,45.000",
                              number=5, radiuses=40)
            assert nearest["waypoints"][0]["hint"]
            assert all(waypoint["name"] == "" for waypoint in nearest["waypoints"])
            nearest_segment = request(base, "nearest", "3.0015,45.000", number=1, radiuses=40)
            assert sorted(nearest_segment["waypoints"][0]["nodes"]) == [2, 3]
            table = request(base, "table", coords, sources=0, destinations=1,
                            annotations="duration", skip_waypoints="true")
            assert table["durations"][0][0] > 0
            area_table_points = "3.005,45.004;3.011,45.004;3.000,45.000"
            both = request(base, "table", area_table_points, annotations="duration,distance")
            assert all(waypoint["name"] == ""
                       for waypoint in both["sources"] + both["destinations"])
            duration = request(base, "table", area_table_points, annotations="duration")
            distance = request(base, "table", area_table_points, annotations="distance")
            assert both["durations"] == duration["durations"]
            assert both["distances"] == distance["distances"]
            # Exercise collisions, duplicate columns, reverse travel and source offsets.
            shared = "3.0013,45;3.0027,45;3.0016,45;3.0013,45;3.001,45.001"
            for indices in ({}, dict(sources="2;0;4", destinations="0;1;3;2")):
                combined = request(base, "table", shared, annotations="duration,distance", **indices)
                times = request(base, "table", shared, annotations="duration", **indices)
                assert times["durations"] == combined["durations"]
                assert all(row[0] == row[2 if indices else 3] for row in times["durations"])
            trip = request(base, "trip", "3.000,45.000;3.001,45.001;3.003,45.000",
                           roundtrip="false", source="first", destination="last",
                           geometries="polyline", steps="false")
            assert [w["waypoint_index"] for w in trip["waypoints"]] == [0, 1, 2]
            assert all(waypoint["name"] == "" for waypoint in trip["waypoints"])
            ordered = request(base, "trip", "3.000,45.000;3.001,45.001;3.003,45.000",
                              roundtrip="false", source="first", destination="last",
                              order_only="true")
            assert ordered == {"code": "Ok", "order": [0, 1, 2]}

            compact_options = dict(overview="full", geometries="polyline6", compact="true",
                                   navigation_stress="true")
            for route_points in (coords, "3.001,45;3.003,45",
                                 "3.0027,45;3.0013,45", "3.0016,45;3.0013,45",
                                 "3.000,45;3.001,45;3.003,45",
                                 "3.000,45;3.003,45;3.000,45"):
                compact = request(base, "route", route_points, **compact_options)
                plain = request(base, "route", route_points,
                                overview="full", geometries="polyline6", annotations="distance")
                leg_offsets = [0]
                for leg in plain["routes"][0]["legs"]:
                    leg_offsets.append(leg_offsets[-1] + len(leg["annotation"]["distance"]))
                assert compact["geometry"] == plain["routes"][0]["geometry"]
                assert compact["leg_offsets"] == leg_offsets
                assert compact["leg_distances"] == [leg["distance"] for leg in plain["routes"][0]["legs"]]
                guided = request(base, "route", route_points, **options)["routes"][0]
                expected = {tuple(round(x, 5) for x in inter["location"]) for leg in guided["legs"]
                            for step in leg["steps"] for inter in step["intersections"]
                            if len(inter["bearings"]) >= 3}
                assert compact["navigation_stress"] == len(expected), (route_points, compact, expected)

            # Interior endpoints need a geodesic around the hole or an access walk
            # to the mesh. Check the reverse direction and a mix on consecutive legs.
            area = request(base, "route", "3.005,45.004;3.011,45.004",
                           overview="full", geometries="geojson")["routes"][0]
            area_coordinates = area["geometry"]["coordinates"]
            assert len(area_coordinates) > 2
            assert [area_coordinates[0], area_coordinates[-1]] == [[3.005, 45.004], [3.011, 45.004]]
            for route_points in ("3.005,45.004;3.011,45.004", "3.011,45.004;3.000,45",
                                 "3.000,45;3.011,45.004;3.005,45.004"):
                area_options = dict(overview="full", geometries="polyline6")
                plain = request(base, "route", route_points, **area_options)["routes"][0]
                compact = request(base, "route", route_points, skip_waypoints="true",
                                  compact="true", **area_options)
                assert compact["geometry"] == plain["geometry"], (route_points, compact, plain)
                assert compact["leg_distances"] == [leg["distance"] for leg in plain["legs"]]
                assert set(compact) == {"code", "geometry", "distance", "leg_distances", "leg_offsets"}

            for start, snap in (("3.000,45", "initial_pair"),
                                ("3.000,45;3.001,45", "last_waypoint")):
                detour = start + ";3.002,45.00018"
                baseline = request(base, "route", detour, **compact_options)
                smarter = request(base, "route", detour, smart_snap=snap, **compact_options)
                assert smarter["distance"] < baseline["distance"] - 150, (snap, baseline, smarter)
                assert smarter["input_waypoints"][-1] == [3.002, 45.0]
            # A change of final snap must leave the preceding legs intact.
            prefix_points = "3.000,45;3.001,45.001;3.001,45"
            for straight in ("false", "true"):
                params = dict(compact_options, continue_straight=straight)
                trial = request(base, "route", prefix_points + ";3.002,45.00018",
                                smart_snap="last_waypoint", **params)
                expected = request(base, "route", prefix_points + ";3.002,45", **params)
                assert trial == expected, (straight, trial, expected)
            for points in ("3.0013,45;3.0016,45", "3.001,45;3.001,45;3.001,45"):
                plain = request(base, "route", points, **compact_options)
                snapped = request(base, "route", points, smart_snap="last_waypoint",
                                  **compact_options)
                assert snapped == plain
            probe = request(base, "route", coords, overview="false", steps="false",
                            alternatives="false")
            assert probe["routes"][0]["duration"] == route["duration"]
            rejected(base, "/match/v1/foot/" + coords, "InvalidService")
            rejected(base, "/tile/v1/foot/tile(0,0,0).mvt", "InvalidService")
            rejected(base, "/route/v1/foot/3.020,45;3.021,45?"
                     "compact=true&overview=full&geometries=polyline6&radiuses=40;40",
                     "NoSegment")
            rejected(base, "/route/v1/foot/" + coords + "?alternatives=true",
                     "NotImplemented")
            rejected(base, "/route/v1/foot/" + coords + "?alternatives=2",
                     "NotImplemented")
            for service, points in (("route", coords), ("table", coords),
                                    ("nearest", "3.001,45.000"), ("trip", coords)):
                rejected(base, f"/{service}/v1/foot/{points}.flatbuffers",
                         "InvalidQuery")
            assert request(base, "route", coords + ".json", **options)["code"] == "Ok"
            payload = {"coordinates": [[3.0, 45.0], [3.003, 45.0]],
                       "format": "json", "overview": "false", "steps": False}
            req = Request(base + "/route/v1/foot", data=json.dumps(payload).encode(),
                          headers={"Content-Type": "application/json"})
            try:
                with urlopen(req, timeout=5) as response:
                    posted = json.load(response)
            except HTTPError as error:
                raise AssertionError((payload, error.code,
                                      error.read().decode(errors="replace"))) from error
            assert posted["code"] == "Ok", posted
            assert posted["routes"][0]["weight"] == probe["routes"][0]["weight"]
            payload["format"] = "flatbuffers"
            req = Request(base + "/route/v1/foot", data=json.dumps(payload).encode(),
                          headers={"Content-Type": "application/json"})
            try:
                with urlopen(req, timeout=5) as response:
                    raise AssertionError("Unsupported binary POST format accepted")
            except HTTPError as error:
                data = json.load(error)
                assert data["code"] == "InvalidQuery", (payload, error.code, data)
            zero = request(base, "route", coords, alternatives=0,
                           overview="false", steps="false")
            assert zero["routes"][0]["weight"] == probe["routes"][0]["weight"]
            probes = [
                ("nearest", "3.0015,45", dict(number=3)),
                ("route", "3.000,45;3.002,45.00018", dict(compact_options, smart_snap="initial_pair")),
                ("route", "3.000,45;3.001,45;3.002,45.00018",
                 dict(compact_options, smart_snap="last_waypoint")),
                ("table", shared, dict(annotations="duration")),
                ("table", shared, dict(annotations="duration,distance")),
                ("table", area_table_points, dict(annotations="duration,distance")),
                ("trip", shared, dict(roundtrip="false", source="first", destination="last",
                                      order_only="true")),
            ]
            expected = [request(base, service, points, **opts) for service, points, opts in probes]
        except Exception:
            print("Router logs:", flush=True)
            subprocess.run(["docker", "logs", cid], check=False)
            raise
        finally:
            docker("rm", "-f", cid)
        packed = Path(tmp) / "packed"
        package(Path(tmp) / "tiny.osrm", packed)
        mount = str(packed.resolve()) + ":/data"
        assert (packed / "tiny.osrm.fileIndex").is_file()
        assert (packed / "tiny.osrm.openareas.fileIndex").is_file()
        docker("run", "--rm", "-v", mount + ":ro", runtime, "osrm-routed",
               "--disable-feature-dataset=GUIDANCE_DETAILS", "--trial=1", "/data/tiny.osrm")
        cid = docker("run", "-d", "--publish", "127.0.0.1::5000",
                     "-v", mount + ":ro", runtime, "osrm-routed",
                     "--disable-feature-dataset=GUIDANCE_DETAILS", "--ip", "0.0.0.0",
                     "/data/tiny.osrm")
        try:
            base = "http://" + docker("port", cid, "5000/tcp")
            for _ in range(60):
                try:
                    request(base, "nearest", "3.0015,45", number=1)
                    break
                except OSError:
                    time.sleep(0.5)
            else:
                raise RuntimeError(docker("logs", cid))
            for (service, points, opts), reference in zip(probes, expected):
                assert request(base, service, points, **opts) == reference, (service, points)
        finally:
            docker("rm", "-f", cid)
        with (packed / "tiny.osrm.fileIndex").open("r+b") as output:
            output.write(b"BADMAGIC")
        corrupt = subprocess.run(
            ["docker", "run", "--rm", "-v", mount + ":ro", runtime, "osrm-routed",
             "--disable-feature-dataset=GUIDANCE_DETAILS", "--trial=1", "/data/tiny.osrm"],
            capture_output=True, text=True, timeout=20)
        assert corrupt.returncode and "Invalid packed R-tree" in corrupt.stdout + corrupt.stderr
        subprocess.run(["docker", "run", "--rm", "--entrypoint", "sh", runtime,
                        "-ec", "command -v osrm-routed; "
                        "for bin in osrm-extract osrm-contract osrm-partition "
                        "osrm-customize osrm-datastore; do "
                        "if command -v \"$bin\"; then exit 1; fi; done"], check=True)
        subprocess.run(["docker", "run", "--rm", "--entrypoint", "sh", tools,
                        "-ec", "for bin in osrm-extract osrm-contract osrm-partition "
                        "osrm-routed; do command -v \"$bin\"; done; "
                        "test -f /opt/foot.lua; test -d /opt/lib; "
                        "test ! -e /opt/car.lua; test ! -e /opt/bicycle.lua; "
                        "for bin in osrm-customize osrm-datastore; do "
                        "if command -v \"$bin\"; then exit 1; fi; done"], check=True)
        print("Dudelka CH HTTP and image smoke test passed")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tools", default="dudelka-osrm-tools:local")
    parser.add_argument("--runtime", default="dudelka-osrm-runtime:local")
    args = parser.parse_args()
    run_smoke(args.tools, args.runtime)
