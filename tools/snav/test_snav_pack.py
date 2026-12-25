import importlib.util
import io
import json
import math
import struct
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path

MODULE_PATH = Path(__file__).with_name("snav_pack.py")
SPEC = importlib.util.spec_from_file_location("snav_pack", MODULE_PATH)
snav = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(snav)


def inverse_grid(x, y):
    radius = snav.GRID_EARTH_R
    phi0 = snav.GRID_ORIGIN_LAT
    lam0 = snav.GRID_ORIGIN_LON
    rho = math.hypot(x, y)
    if rho == 0:
        return math.degrees(phi0), math.degrees(lam0)
    c = rho / radius
    phi = math.asin(math.cos(c) * math.sin(phi0) +
                    y * math.sin(c) * math.cos(phi0) / rho)
    lam = lam0 + math.atan2(
        x * math.sin(c),
        rho * math.cos(phi0) * math.cos(c) -
        y * math.sin(phi0) * math.sin(c))
    return math.degrees(phi), math.degrees(lam)


class SnavV2Tests(unittest.TestCase):
    def test_projection_and_clipping(self):
        self.assertEqual(snav.project_grid(106.0, 16.0), (0.0, 0.0))
        clipped = snav.clip_segment(490, 25, 510, 25, 0, 0, 500, 500)
        self.assertIsNotNone(clipped)
        self.assertAlmostEqual(clipped[0][0], 490)
        self.assertAlmostEqual(clipped[1][0], 500)
        self.assertIsNone(snav.clip_segment(10, 510, 20, 520, 0, 0, 500, 500))

    def test_highway_and_oneway_mapping(self):
        self.assertEqual(snav.road_style("motorway"), 0)
        self.assertEqual(snav.road_style("primary"), 2)
        self.assertEqual(snav.road_style("residential"), 5)
        self.assertEqual(snav.road_style("service"), 6)
        self.assertEqual(snav.oneway_value("yes"), 1)
        self.assertEqual(snav.oneway_value("-1"), 2)
        self.assertEqual(snav.oneway_value("no"), 0)

    def test_build_verify_and_clip_way_across_grid_boundary(self):
        with tempfile.TemporaryDirectory() as work:
            root = Path(work)
            source = root / "sample.osm"
            output = root / "sample.snav"
            lat1, lon1 = inverse_grid(490.0, 25.0)
            lat2, lon2 = inverse_grid(510.0, 25.0)
            source.write_text(
                '<?xml version="1.0" encoding="UTF-8"?>\n'
                '<osm version="0.6" generator="SNAV v2 unit test">\n'
                f'<node id="1" lat="{lat1:.12f}" lon="{lon1:.12f}"/>\n'
                f'<node id="2" lat="{lat2:.12f}" lon="{lon2:.12f}"/>\n'
                '<way id="9001001"><nd ref="1"/><nd ref="2"/>'
                '<tag k="highway" v="residential"/>'
                '<tag k="name" v="Test Road"/>'
                '<tag k="oneway" v="yes"/></way>\n'
                '</osm>\n',
                encoding="utf-8"
            )

            with redirect_stdout(io.StringIO()):
                snav.build(type("Args", (), {
                    "pbf": str(source),
                    "output": str(output),
                    "allow_over_2gb": False,
                })())
                snav.verify(output)

            with output.open("rb") as f:
                values = snav.HEADER.unpack(f.read(snav.HEADER.size))
                (magic, version, header_size, cell_count, entry_size,
                 manifest_off, manifest_len, index_off, tile_data_off,
                 tile_data_len, pbf_off, pbf_len, *bounds) = values
                self.assertEqual(magic, snav.MAGIC)
                self.assertEqual(version, 2)
                self.assertEqual(header_size, 128)
                self.assertEqual(entry_size, snav.ENTRY_SIZE)
                self.assertEqual(cell_count, 2)

                f.seek(manifest_off)
                manifest = json.loads(f.read(manifest_len))
                self.assertEqual(manifest["grid_size_m"], 500.0)
                self.assertEqual(manifest["road_fragment_count"], 2)

                cells = []
                for index in range(cell_count):
                    f.seek(index_off + index * entry_size)
                    entry = snav.ENTRY.unpack(f.read(entry_size))
                    gx, gy, offset, length, crc, record_count = entry
                    f.seek(tile_data_off + offset)
                    payload = f.read(length)
                    self.assertEqual(snav.zlib.crc32(payload) & 0xffffffff, crc)
                    tile_magic, payload_version, payload_count = snav.TILE_HEADER.unpack_from(payload)
                    self.assertEqual(tile_magic, b"SV2T")
                    self.assertEqual(payload_version, 2)
                    self.assertEqual(payload_count, 1)
                    record = snav.RECORD_HEADER.unpack_from(payload, snav.TILE_HEADER.size)
                    way_id, feature_type, style, oneway, point_count, class_len, name_len = record
                    pos = snav.TILE_HEADER.size + snav.RECORD_HEADER.size
                    class_name = payload[pos:pos + class_len].decode("utf-8")
                    pos += class_len
                    name = payload[pos:pos + name_len].decode("utf-8")
                    pos += name_len
                    points = [struct.unpack_from("<HH", payload, pos + i * 4)
                              for i in range(point_count)]
                    self.assertEqual(way_id, 9001001)
                    self.assertEqual(feature_type, 1)
                    self.assertEqual(style, 5)
                    self.assertEqual(oneway, 1)
                    self.assertEqual(class_name, "highway=residential")
                    self.assertEqual(name, "Test Road")
                    cells.append((gx, gy, points))

                cells.sort(key=lambda item: item[0])
                self.assertEqual(cells[0][0], 0)
                self.assertEqual(cells[1][0], 1)
                self.assertEqual(cells[0][2][-1][0], 50000)
                self.assertEqual(cells[1][2][0][0], 0)
                self.assertEqual(pbf_off + pbf_len, output.stat().st_size)
                self.assertGreater(tile_data_len, 0)


    def test_polygon_clip_stays_inside_500m_cell(self):
        polygon = [(490.0, 100.0), (510.0, 100.0),
                   (510.0, 200.0), (490.0, 200.0)]
        left = snav.clip_polygon(polygon, 0.0, 0.0, 500.0, 500.0)
        right = snav.clip_polygon(polygon, 500.0, 0.0, 1000.0, 500.0)
        self.assertIsNotNone(left)
        self.assertIsNotNone(right)
        self.assertGreaterEqual(len(left), 4)
        self.assertGreaterEqual(len(right), 4)
        for x, y in left:
            self.assertGreaterEqual(x, 0.0)
            self.assertLessEqual(x, 500.0)
            self.assertGreaterEqual(y, 0.0)
            self.assertLessEqual(y, 500.0)
        for x, y in right:
            self.assertGreaterEqual(x, 500.0)
            self.assertLessEqual(x, 1000.0)

    def test_build_verify_mixed_lines_polygons_and_pois(self):
        with tempfile.TemporaryDirectory() as work:
            root = Path(work)
            source = root / "mixed.osm"
            output = root / "mixed.snav"

            def node_xml(node_id, x, y, tags=""):
                lat, lon = inverse_grid(x, y)
                return (f'<node id="{node_id}" lat="{lat:.12f}" lon="{lon:.12f}">'
                        f'{tags}</node>\n')

            xml = [
                '<?xml version="1.0" encoding="UTF-8"?>\n',
                '<osm version="0.6" generator="SNAV mixed feature test">\n',
                node_xml(1, 490.0, 25.0),
                node_xml(2, 510.0, 25.0),
                node_xml(10, 100.0, 100.0),
                node_xml(11, 200.0, 100.0),
                node_xml(12, 200.0, 200.0),
                node_xml(13, 100.0, 200.0),
                node_xml(20, 300.0, 50.0),
                node_xml(21, 350.0, 50.0),
                node_xml(30, 250.0, 250.0,
                         '<tag k="amenity" v="cafe"/><tag k="name" v="Test Cafe"/>'),
                node_xml(40, 40.0, 300.0),
                node_xml(41, 180.0, 300.0),
                node_xml(42, 180.0, 420.0),
                node_xml(43, 40.0, 420.0),
                '<way id="9001001"><nd ref="1"/><nd ref="2"/>'
                '<tag k="highway" v="residential"/><tag k="name" v="Test Road"/>'
                '<tag k="oneway" v="yes"/></way>\n',
                '<way id="9001002"><nd ref="10"/><nd ref="11"/><nd ref="12"/>'
                '<nd ref="13"/><nd ref="10"/><tag k="building" v="yes"/>'
                '<tag k="name" v="Test Building"/></way>\n',
                '<way id="9001003"><nd ref="20"/><nd ref="21"/>'
                '<tag k="waterway" v="stream"/><tag k="name" v="Test Stream"/></way>\n',
                '<way id="9001004"><nd ref="40"/><nd ref="41"/><nd ref="42"/></way>\n',
                '<way id="9001005"><nd ref="42"/><nd ref="43"/><nd ref="40"/></way>\n',
                '<relation id="9002000"><member type="way" ref="9001004" role="outer"/>',
                '<member type="way" ref="9001005" role="outer"/>',
                '<tag k="type" v="multipolygon"/><tag k="landuse" v="forest"/>',
                '<tag k="name" v="Test Multipolygon"/></relation>\n',
                '</osm>\n'
            ]
            source.write_text("".join(xml), encoding="utf-8")

            with redirect_stdout(io.StringIO()):
                snav.build(type("Args", (), {
                    "pbf": str(source),
                    "output": str(output),
                    "allow_over_2gb": False,
                })())
                snav.verify(output)

            found = set()
            with output.open("rb") as f:
                values = snav.HEADER.unpack(f.read(snav.HEADER.size))
                (_, _, _, cell_count, entry_size, manifest_off, manifest_len,
                 index_off, tile_data_off, _, _, _, *_) = values
                self.assertEqual(cell_count, 2)
                f.seek(manifest_off)
                manifest = json.loads(f.read(manifest_len))
                self.assertEqual(manifest["feature_count"], 6)
                self.assertEqual(manifest["line_feature_count"], 3)
                self.assertEqual(manifest["polygon_feature_count"], 2)
                self.assertEqual(manifest["point_feature_count"], 1)

                for index in range(cell_count):
                    f.seek(index_off + index * entry_size)
                    gx, gy, offset, length, crc, record_count = snav.ENTRY.unpack(f.read(entry_size))
                    f.seek(tile_data_off + offset)
                    payload = f.read(length)
                    self.assertEqual(snav.zlib.crc32(payload) & 0xffffffff, crc)
                    magic, payload_version, payload_count = snav.TILE_HEADER.unpack_from(payload)
                    self.assertEqual(magic, b"SV2T")
                    self.assertEqual(payload_version, 2)
                    self.assertEqual(payload_count, record_count)
                    pos = snav.TILE_HEADER.size
                    for _ in range(record_count):
                        (way_id, feature_type, style, oneway, point_count,
                         class_len, name_len) = snav.RECORD_HEADER.unpack_from(payload, pos)
                        pos += snav.RECORD_HEADER.size
                        class_name = payload[pos:pos + class_len].decode("utf-8")
                        pos += class_len
                        name = payload[pos:pos + name_len].decode("utf-8")
                        pos += name_len
                        coords = []
                        for _ in range(point_count):
                            x, y = struct.unpack_from("<HH", payload, pos)
                            pos += 4
                            self.assertLessEqual(x, 50000)
                            self.assertLessEqual(y, 50000)
                            coords.append((x, y))
                        found.add((feature_type, class_name, name, way_id, point_count))
                    self.assertEqual(pos, len(payload))

            self.assertTrue(any(ft == 1 and cls == "highway=residential" and
                                name == "Test Road" and oneway_points >= 2
                                for ft, cls, name, way_id, oneway_points in found))
            self.assertTrue(any(ft == 1 and cls == "waterway=stream" and
                                name == "Test Stream"
                                for ft, cls, name, *_ in found))
            self.assertTrue(any(ft == 2 and cls == "building=yes" and
                                name == "Test Building" and points >= 3
                                for ft, cls, name, way_id, points in found))
            self.assertTrue(any(ft == 3 and cls == "amenity=cafe" and
                                name == "Test Cafe" and points == 1
                                for ft, cls, name, way_id, points in found))
            self.assertTrue(any(ft == 2 and cls == "landuse=forest" and
                                name == "Test Multipolygon" and points >= 3
                                for ft, cls, name, way_id, points in found))


if __name__ == "__main__":
    unittest.main()
