import hashlib
import io
from pathlib import Path
import struct
import tarfile
import tempfile
import unittest
import zlib

import dudelka_package as pkg


def archive(path, members):
    with tarfile.open(path, "w") as stream:
        for key, data in members.items():
            member = tarfile.TarInfo(key)
            member.size = len(data)
            stream.addfile(member, io.BytesIO(data))


class PackageTests(unittest.TestCase):
    def setUp(self):
        root = tempfile.TemporaryDirectory()
        self.addCleanup(root.cleanup)
        self.base = Path(root.name) / "map.osrm"
        self.output = self.base.parent / "release"
        for suffix in pkg.CORE + pkg.GUIDANCE + ("edges", "turn_weight_penalties",
                                                  "turn_duration_penalties", "ebg"):
            self.file(suffix).write_bytes(b"fixture")
        self.checksum = b"abcd"
        self.ch = {"/ch/connectivity_checksum": self.checksum,
                   "/ch/metrics/duration/contracted_graph/edge_array16": bytes(16),
                   "/ch/metrics/duration/contracted_graph/node_array": bytes(12),
                   "/ch/turn_penalty/weight": bytes(2)}
        archive(self.file("hsgr"), self.ch)
        archive(self.file("ebg_nodes"),
                {"/common/ebg_node_data/connectivity_checksum": self.checksum})
        archive(self.file("nbg_nodes"), {"/common/nbn_data/coordinates": bytes(32)})
        archive(self.file("ramIndex"),
                {"/common/rtree/search_tree_level_starts": struct.pack("<QQ", 0, 1)})
        self.header = struct.pack("<8sII48x", b"OSRMLF01", 1, 204)
        self.record = struct.pack("<4I", 0xfc000001, 0xffffffff, 0xbc000002, 3)
        self.file("fileIndex").write_bytes(self.header + self.record)

    def file(self, suffix):
        return Path(f"{self.base}.{suffix}")

    def test_default_and_manifest(self):
        pkg.package(self.base, self.output)
        files = {f"map.osrm.{s}" for s in pkg.CORE}
        manifest = self.output / "SHA256SUMS"
        self.assertEqual({p.name for p in self.output.iterdir()}, files | {manifest.name})
        self.assertEqual(manifest.read_text().splitlines(), [
            f"{hashlib.sha256((self.output / name).read_bytes()).hexdigest()}  {name}"
            for name in sorted(files)])
        for name in files:
            self.assertEqual((self.base.parent / name).read_bytes(), (self.output / name).read_bytes())
        with self.assertRaises(FileExistsError):
            pkg.package(self.base, self.output)

    def test_reject_raw_and_inconsistent_index(self):
        for data in (bytes(80), b"short", self.header, self.header + self.record + b"x",
                     self.header[:-1] + b"x" + self.record,
                     struct.pack("<8sII48x", b"OSRMLF01", 205, 204) + 205 * self.record):
            with self.subTest(length=len(data)):
                self.file("fileIndex").write_bytes(data)
                with self.assertRaises(ValueError):
                    pkg.package(self.base, self.output)
                self.assertFalse(self.output.exists())

    def test_preserve_areas_and_guidance(self):
        for suffix in pkg.AREAS:
            self.file(suffix).write_bytes(b"area")
        pkg.package(self.base, self.output, guidance=True)
        for suffix in pkg.AREAS + pkg.GUIDANCE:
            self.assertEqual((self.output / self.file(suffix).name).read_bytes(),
                             self.file(suffix).read_bytes())

    def test_reject_incomplete_areas(self):
        self.file("openareas").touch()
        with self.assertRaises(FileNotFoundError):
            pkg.package(self.base, self.output)
        self.assertFalse(self.output.exists())

    def test_mismatched_graph(self):
        self.ch["/ch/connectivity_checksum"] = b"oops"
        archive(self.file("hsgr"), self.ch)
        with self.assertRaisesRegex(ValueError, "checksums differ"):
            pkg.package(self.base, self.output)
        self.assertFalse(self.output.exists())

    def test_rql_edges_are_checked_and_retained(self):
        self.ch[pkg.RQL] = struct.pack("<I", zlib.crc32(b"edges"))
        archive(self.file("hsgr"), self.ch)
        for data in (b"wrong", b"edges"):
            archive(self.file("ebg"), {"/common/connectivity_checksum": self.checksum,
                                       "/common/edge_based_edge_list": data})
            if data == b"wrong":
                with self.assertRaisesRegex(ValueError, "RQL edge checksum"):
                    pkg.package(self.base, self.output)
            else:
                pkg.package(self.base, self.output)
        self.assertEqual((self.output / "map.osrm.ebg").read_bytes(), self.file("ebg").read_bytes())


if __name__ == "__main__":
    unittest.main()
