#!/usr/bin/env python3
"""Stage a fresh Dudelka CH mmap query directory from a finished graph."""

import argparse
import hashlib
from pathlib import Path
import shutil
import struct
import tarfile
import tempfile
import zlib


CORE = ("datasource_names", "ebg_nodes", "fileIndex", "geometry", "hsgr",
        "icd", "nbg_nodes", "properties", "ramIndex", "timestamp")
GUIDANCE = ("maneuver_overrides", "tld", "tls")
AREAS = ("openareas", "openareas.ramIndex", "openareas.fileIndex")
RQL = "/preprocessing/rql/v1/ebg_crc"
HEADER = struct.Struct("<8sII48s")
LEAF_SIZE = 204


def scalar(archive, key):
    member = archive.getmember(key)
    if member.size != 4 or not member.isfile():
        raise ValueError(f"Invalid {key} in {archive.name}")
    return int.from_bytes(archive.extractfile(member).read(), "little")


def validate_graph(base):
    with tarfile.open(f"{base}.hsgr") as ch, tarfile.open(f"{base}.ebg_nodes") as nodes:
        edges = ch.getmember("/ch/metrics/duration/contracted_graph/edge_array16")
        if not edges.size or edges.size % 16 or "/ch/turn_penalty/duration" in ch.getnames():
            raise ValueError("Expected duration-only CH")
        ch.getmember("/ch/turn_penalty/weight")
        checksum = scalar(ch, "/ch/connectivity_checksum")
        if checksum != scalar(nodes, "/common/ebg_node_data/connectivity_checksum"):
            raise ValueError("CH and edge-based node checksums differ")
        if RQL not in ch.getnames():
            return False
        with tarfile.open(f"{base}.ebg") as ebg:
            if scalar(ebg, "/common/connectivity_checksum") != checksum:
                raise ValueError("RQL connectivity checksum mismatch")
            records = ebg.extractfile("/common/edge_based_edge_list")
            crc = 0
            while block := records.read(1 << 20):
                crc = zlib.crc32(block, crc)
            if crc != scalar(ch, RQL):
                raise ValueError("RQL edge checksum mismatch")
        return True


def validate_index(base):
    index = Path(f"{base}.fileIndex")
    with index.open("rb") as stream:
        header = stream.read(HEADER.size)
    if len(header) != HEADER.size:
        raise ValueError("Invalid packed R-tree extent. Rebuild the graph.")
    magic, count, capacity, padding = HEADER.unpack(header)
    if (magic != b"OSRMLF01" or not count or capacity != LEAF_SIZE or any(padding) or
            index.stat().st_size != HEADER.size + count * 16):
        raise ValueError("Invalid packed R-tree header. Rebuild the graph.")
    with tarfile.open(f"{base}.ramIndex") as tree:
        levels = tree.extractfile("/common/rtree/search_tree_level_starts").read()
        if len(levels) < 16 or len(levels) % 8:
            raise ValueError("Invalid R-tree levels")
        begin, end = struct.unpack_from("<QQ", levels, len(levels) - 16)
        if end - begin != (count + LEAF_SIZE - 1) // LEAF_SIZE:
            raise ValueError("R-tree leaf count does not match fileIndex")


def package(base, destination, *, guidance=False):
    if base.suffix != ".osrm":
        raise ValueError("Use the graph prefix ending in .osrm")
    if destination.exists():
        raise FileExistsError(destination)
    if (base.parent / ".osrm-compact-incomplete").exists():
        raise ValueError("Dataset compaction is incomplete")
    validate_index(base)
    suffixes = CORE + (GUIDANCE if guidance else ())
    if any(Path(f"{base}.{suffix}").exists() for suffix in AREAS):
        suffixes += AREAS
    if validate_graph(base):
        suffixes += ("ebg",)
    destination.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=destination.parent) as tmp:
        staged = Path(tmp) / "query"
        staged.mkdir()
        hashes = []
        for suffix in sorted(suffixes):
            source = Path(f"{base}.{suffix}")
            target = staged / source.name
            shutil.copyfile(source, target)
            with target.open("rb") as stream:
                digest = hashlib.file_digest(stream, "sha256").hexdigest()
            hashes.append(f"{digest}  {target.name}\n")
        (staged / "SHA256SUMS").write_text("".join(hashes), encoding="utf-8", newline="\n")
        staged.rename(destination)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("base", type=Path, help="Preprocessed map.osrm prefix")
    parser.add_argument("destination", type=Path, help="New directory for a single graph")
    parser.add_argument("--guidance", action="store_true", help="Include full guidance details")
    args = parser.parse_args()
    try:
        package(args.base, args.destination, guidance=args.guidance)
    except (OSError, ValueError, KeyError, tarfile.TarError) as error:
        parser.error(str(error))
    if not args.guidance:
        print("Start osrm-routed with --disable-feature-dataset=GUIDANCE_DETAILS")


if __name__ == "__main__":
    main()
