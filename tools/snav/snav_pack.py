#!/usr/bin/env python3
"""Build and verify SNAV v2: 500 m Azimuthal Equidistant mixed-feature grid plus untouched OSM PBF."""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import sqlite3
import struct
import tempfile
import zlib
from pathlib import Path

try:
    import osmium
except ImportError as exc:
    raise SystemExit("Missing dependency: install python -m pip install osmium") from exc

MAGIC = b"SNAVPKG\0"
VERSION = 2
HEADER_SIZE = 128
HEADER = struct.Struct("<8sIIIIQQQQQQQ4d")
ENTRY = struct.Struct("<iiQIII")  # grid_x, grid_y, relative offset, bytes, CRC32, road records
ENTRY_SIZE = ENTRY.size
GRID_METERS = 500.0
GRID_EARTH_R = 6371008.8
GRID_ORIGIN_LAT = math.radians(16.0)
GRID_ORIGIN_LON = math.radians(106.0)
MAX_SAFE_BYTES = 1_900_000_000
MAX_CELL_BYTES = 2 * 1024 * 1024
TILE_HEADER = struct.Struct("<4sII")  # SV2T, payload version, record count
RECORD_HEADER = struct.Struct("<QBBBBHH")  # id, type, style, oneway, points, class bytes, name bytes
MAX_POINTS = 64


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(8 * 1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def project_grid(lon: float, lat: float) -> tuple[float, float]:
    """Spherical azimuthal-equidistant grid centered over Vietnam."""
    phi = math.radians(max(-89.0, min(89.0, lat)))
    lam = math.radians(lon)
    dlam = lam - GRID_ORIGIN_LON
    sin0, cos0 = math.sin(GRID_ORIGIN_LAT), math.cos(GRID_ORIGIN_LAT)
    sinp, cosp = math.sin(phi), math.cos(phi)
    cos_c = max(-1.0, min(1.0, sin0 * sinp + cos0 * cosp * math.cos(dlam)))
    c = math.acos(cos_c)
    if c < 1e-12:
        return 0.0, 0.0
    sin_c = math.sin(c)
    if abs(sin_c) < 1e-12:
        raise ValueError("Coordinate is antipodal to the SNAV grid origin.")
    k = c / sin_c
    x = GRID_EARTH_R * k * cosp * math.sin(dlam)
    y = GRID_EARTH_R * k * (cos0 * sinp - sin0 * cosp * math.cos(dlam))
    return x, y


def clip_segment(x0: float, y0: float, x1: float, y1: float,
                 left: float, bottom: float, right: float, top: float):
    """Liang-Barsky clip; returns endpoints in the cell or None."""
    dx, dy = x1 - x0, y1 - y0
    t0, t1 = 0.0, 1.0
    for p, q in ((-dx, x0 - left), (dx, right - x0),
                 (-dy, y0 - bottom), (dy, top - y0)):
        if abs(p) < 1e-12:
            if q < 0:
                return None
            continue
        r = q / p
        if p < 0:
            if r > t1:
                return None
            t0 = max(t0, r)
        else:
            if r < t0:
                return None
            t1 = min(t1, r)
    if t1 - t0 <= 1e-10:
        return None
    return ((x0 + t0 * dx, y0 + t0 * dy),
            (x0 + t1 * dx, y0 + t1 * dy))


def road_style(highway: str) -> int:
    if highway in ("motorway", "motorway_link"): return 0
    if highway in ("trunk", "trunk_link"): return 1
    if highway in ("primary", "primary_link"): return 2
    if highway in ("secondary", "secondary_link"): return 3
    if highway in ("tertiary", "tertiary_link"): return 4
    if highway in ("residential", "unclassified", "living_street", "road"): return 5
    if highway in ("service", "pedestrian", "busway", "bus_guideway"): return 6
    return 7


def oneway_value(value: str | None, highway: str | None = None,
                 junction: str | None = None) -> int:
    if value is not None:
        value = value.strip().lower()
        if value in ("yes", "1", "true"): return 1
        if value == "-1": return 2
        return 0
    # OSM's implied defaults where a one-way tag is commonly omitted.
    if junction == "roundabout" or highway in ("motorway", "motorway_link"):
        return 1
    return 0


def utf8_prefix(value: str, limit: int) -> bytes:
    raw = value.encode("utf-8")
    if len(raw) <= limit:
        return raw
    return raw[:limit].decode("utf-8", "ignore").encode("utf-8")


def feature_class(tags) -> str:
    priority = ("highway", "waterway", "railway", "aeroway", "aerialway",
                "building", "landuse", "natural", "leisure", "amenity",
                "public_transport", "place", "shop", "tourism", "healthcare",
                "emergency", "historic", "man_made", "power", "barrier",
                "boundary", "office", "craft", "military")
    for key in priority:
        value = tags.get(key)
        if value: return f"{key}={value}"
    for tag in tags:
        key, value = tag.k, tag.v
        if key not in ("name", "name:vi", "source", "created_by", "note", "fixme") and value:
            return f"{key}={value}"
    return "other"


def line_style_for_tags(tags) -> int:
    if tags.get("highway"): return road_style(tags.get("highway"))
    if tags.get("waterway"): return 10
    if tags.get("railway"): return 8
    if tags.get("aeroway"): return 9
    if tags.get("boundary"): return 12
    return 11


def polygon_style_for_tags(tags) -> int | None:
    if tags.get("building") and tags.get("building") != "no": return 3
    if (tags.get("natural") in ("water", "wetland", "bay", "coastline") or
            tags.get("waterway") == "riverbank" or tags.get("landuse") == "reservoir" or
            tags.get("water")): return 1
    if tags.get("bridge") and tags.get("bridge") != "no": return 5
    if tags.get("highway") and tags.get("area") == "yes": return 4
    if tags.get("landuse") or tags.get("natural") in (
            "wood", "forest", "grassland", "scrub", "heath", "bare_rock",
            "sand", "beach", "mud", "grass", "fell"): return 0
    if any(tags.get(k) for k in ("amenity", "leisure", "tourism", "historic",
            "public_transport", "shop", "office", "craft", "military", "place",
            "man_made", "aeroway", "railway", "power", "healthcare",
            "emergency", "barrier")): return 2
    return None


def clip_polygon(points, left: float, bottom: float, right: float, top: float):
    """Sutherland-Hodgman clip of a polygon against one square cell."""
    output = list(points)
    for axis, boundary, keep_greater in (
        (0, left, True), (0, right, False), (1, bottom, True), (1, top, False)
    ):
        def inside(point):
            return point[axis] >= boundary if keep_greater else point[axis] <= boundary
        source, output = output, []
        if not source: break
        previous = source[-1]
        previous_inside = inside(previous)
        for current in source:
            current_inside = inside(current)
            if current_inside != previous_inside:
                delta = current[axis] - previous[axis]
                if abs(delta) > 1e-12:
                    t = (boundary - previous[axis]) / delta
                    output.append((previous[0] + t * (current[0] - previous[0]),
                                   previous[1] + t * (current[1] - previous[1])))
            if current_inside: output.append(current)
            previous, previous_inside = current, current_inside
    compact = []
    for point in output:
        if not compact or math.hypot(point[0] - compact[-1][0],
                                     point[1] - compact[-1][1]) > 0.01:
            compact.append(point)
    if len(compact) > 1 and math.hypot(compact[0][0] - compact[-1][0],
                                       compact[0][1] - compact[-1][1]) <= 0.01:
        compact.pop()
    return compact if len(compact) >= 3 else None


def bounded_points(points, limit: int = MAX_POINTS):
    if len(points) <= limit: return points
    return [points[round(i * (len(points) - 1) / (limit - 1))]
            for i in range(limit)]


class GridBuilder(osmium.SimpleHandler):
    def __init__(self, db: sqlite3.Connection):
        super().__init__()
        self.db = db
        self.pending = []
        self.ways_seen = self.nodes_seen = self.fragments = 0
        self.line_features = self.polygon_features = self.point_features = 0
        self.min_lon = self.min_lat = float("inf")
        self.max_lon = self.max_lat = float("-inf")

    def _bounds(self, lon, lat):
        self.min_lon = min(self.min_lon, lon); self.max_lon = max(self.max_lon, lon)
        self.min_lat = min(self.min_lat, lat); self.max_lat = max(self.max_lat, lat)

    def flush(self):
        if self.pending:
            self.db.executemany(
                "INSERT INTO fragments(gx,gy,way_id,feature_type,style,oneway,class_name,name,points) "
                "VALUES(?,?,?,?,?,?,?,?,?)", self.pending)
            self.pending.clear()

    def _record(self, gx, gy, osm_id, feature_type, style, oneway,
                class_name, name, points):
        encoded = bytearray()
        for x, y in points:
            px = max(0, min(50000, int(round((x - gx * GRID_METERS) * 100))))
            py = max(0, min(50000, int(round((y - gy * GRID_METERS) * 100))))
            encoded += struct.pack("<HH", px, py)
        self.pending.append((gx, gy, int(osm_id), feature_type, style, oneway,
                             class_name, name, bytes(encoded)))
        self.fragments += 1
        if feature_type == 1: self.line_features += 1
        elif feature_type == 2: self.polygon_features += 1
        else: self.point_features += 1
        if len(self.pending) >= 10000: self.flush()

    def node(self, node):
        meaningful_keys = [tag.k for tag in node.tags
                           if tag.k not in ("source", "created_by", "note", "fixme") and tag.v]
        if not meaningful_keys or not node.location.valid(): return
        self.nodes_seen += 1
        lon, lat = float(node.location.lon), float(node.location.lat)
        self._bounds(lon, lat)
        x, y = project_grid(lon, lat)
        gx, gy = math.floor(x / GRID_METERS), math.floor(y / GRID_METERS)
        keys = set(meaningful_keys)
        style = 1 if keys.intersection(("public_transport", "railway", "bus", "tram", "station")) else (
                2 if keys.intersection(("emergency", "fire_station", "ambulance")) else 0)
        self._record(gx, gy, int(node.id), 3, style, 0, feature_class(node.tags),
                     node.tags.get("name") or node.tags.get("name:vi") or "", [(x, y)])
        if self.nodes_seen % 100000 == 0: self.flush()

    def area(self, area):
        """Index outer rings of closed-way areas and relation multipolygons."""
        tags = area.tags
        style = polygon_style_for_tags(tags)
        if style is None:
            return
        class_name = feature_class(tags)
        name = tags.get("name") or tags.get("name:vi") or ""
        # Area IDs are generated in a separate namespace by libosmium and
        # remain stable for both way-derived areas and relation areas.
        area_id = int(area.id)
        for outer_ring in area.outer_rings():
            ring = []
            for node in outer_ring:
                loc = node.location
                if not loc.valid():
                    ring = []
                    break
                lon, lat = float(node.lon), float(node.lat)
                self._bounds(lon, lat)
                ring.append(project_grid(lon, lat))
            if len(ring) >= 4 and math.hypot(
                    ring[0][0] - ring[-1][0], ring[0][1] - ring[-1][1]) < 0.05:
                ring = ring[:-1]
            if len(ring) < 3:
                continue
            gx0 = math.floor(min(point[0] for point in ring) / GRID_METERS)
            gx1 = math.floor(max(point[0] for point in ring) / GRID_METERS)
            gy0 = math.floor(min(point[1] for point in ring) / GRID_METERS)
            gy1 = math.floor(max(point[1] for point in ring) / GRID_METERS)
            if (gx1 - gx0 + 1) * (gy1 - gy0 + 1) > 4096:
                continue
            for gx in range(gx0, gx1 + 1):
                for gy in range(gy0, gy1 + 1):
                    clipped = clip_polygon(ring, gx * GRID_METERS, gy * GRID_METERS,
                                           (gx + 1) * GRID_METERS, (gy + 1) * GRID_METERS)
                    if clipped:
                        self._record(gx, gy, area_id, 2, style, 0,
                                     class_name, name, bounded_points(clipped))

    def way(self, way):
        if len(way.tags) == 0: return
        self.ways_seen += 1
        coords = []
        for node in way.nodes:
            loc = node.location
            if not loc.valid(): return
            lon, lat = float(loc.lon), float(loc.lat)
            self._bounds(lon, lat)
            coords.append(project_grid(lon, lat))
        if len(coords) < 2: return

        tags = way.tags
        cls = feature_class(tags)
        name = tags.get("name") or tags.get("name:vi") or ""
        closed = len(coords) >= 4 and math.hypot(
            coords[0][0] - coords[-1][0], coords[0][1] - coords[-1][1]) < 0.05
        polygon_style = polygon_style_for_tags(tags) if closed else None

        if polygon_style is not None:
            # Closed area ways are emitted through the area() callback below,
            # which uses PyOsmium's topology-aware area assembler.
            return

        style = line_style_for_tags(tags)
        highway = tags.get("highway")
        direction = oneway_value(tags.get("oneway"), highway, tags.get("junction"))
        paths: dict[tuple[int, int], list[list[tuple[float, float]]]] = {}
        active: dict[tuple[int, int], list[tuple[float, float]]] = {}
        for (x0, y0), (x1, y1) in zip(coords, coords[1:]):
            gx0, gx1 = math.floor(min(x0, x1) / GRID_METERS), math.floor(max(x0, x1) / GRID_METERS)
            gy0, gy1 = math.floor(min(y0, y1) / GRID_METERS), math.floor(max(y0, y1) / GRID_METERS)
            if (gx1 - gx0 + 1) * (gy1 - gy0 + 1) > 4096: continue
            for gx in range(gx0, gx1 + 1):
                for gy in range(gy0, gy1 + 1):
                    clipped = clip_segment(x0, y0, x1, y1,
                        gx * GRID_METERS, gy * GRID_METERS,
                        (gx + 1) * GRID_METERS, (gy + 1) * GRID_METERS)
                    if clipped is None: continue
                    p0, p1 = clipped
                    if math.hypot(p1[0] - p0[0], p1[1] - p0[1]) < 0.05: continue
                    key = (gx, gy)
                    current = active.get(key)
                    if current and math.hypot(current[-1][0] - p0[0], current[-1][1] - p0[1]) < 0.03:
                        if math.hypot(current[-1][0] - p1[0], current[-1][1] - p1[1]) > 0.001:
                            current.append(p1)
                    else:
                        current = [p0, p1]
                        paths.setdefault(key, []).append(current)
                        active[key] = current
        for (gx, gy), fragments in paths.items():
            for path in fragments:
                start = 0
                while start < len(path) - 1:
                    self._record(gx, gy, int(way.id), 1, style, direction, cls, name,
                                 path[start:min(start + MAX_POINTS, len(path))])
                    if start + MAX_POINTS >= len(path): break
                    start += MAX_POINTS - 1
        if self.ways_seen % 100000 == 0: self.flush()

def build(args: argparse.Namespace) -> None:
    pbf = Path(args.pbf).resolve()
    output = Path(args.output).resolve()
    if not pbf.is_file():
        raise SystemExit(f"Input PBF not found: {pbf}")
    if output == pbf:
        raise SystemExit("Output must not overwrite the source PBF.")

    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="snav-v2-") as work:
        db_path = Path(work) / "grid.sqlite"
        db = sqlite3.connect(db_path)
        try:
            db.execute("PRAGMA journal_mode=OFF")
            db.execute("PRAGMA synchronous=OFF")
            db.execute("PRAGMA temp_store=FILE")
            db.execute("""CREATE TABLE fragments(
                gx INTEGER NOT NULL, gy INTEGER NOT NULL, way_id INTEGER NOT NULL,
                feature_type INTEGER NOT NULL, style INTEGER NOT NULL,
                oneway INTEGER NOT NULL, class_name TEXT NOT NULL,
                name TEXT NOT NULL, points BLOB NOT NULL)""")
            handler = GridBuilder(db)
            handler.apply_file(str(pbf), locations=True, idx="flex_mem")
            handler.flush()
            db.commit()
            if handler.fragments == 0:
                raise SystemExit("No tagged OSM line, polygon or point features were found in the PBF.")
            db.execute("CREATE INDEX cell_order ON fragments(gx,gy)")
            db.commit()

            cell_count = db.execute(
                "SELECT COUNT(*) FROM (SELECT gx,gy FROM fragments GROUP BY gx,gy)"
            ).fetchone()[0]
            road_count = db.execute("SELECT COUNT(*) FROM fragments").fetchone()[0]
            bounds = [handler.min_lon, handler.min_lat, handler.max_lon, handler.max_lat]
            manifest = {
                "format": "SmartNav Offline Map Package",
                "container": "SNAVPKG",
                "container_version": VERSION,
                "tile_scheme": "metric-grid",
                "tile_projection": "Azimuthal Equidistant (spherical), centered at 16N 106E",
                "grid_origin_latitude": 16.0,
                "grid_origin_longitude": 106.0,
                "grid_size_m": GRID_METERS,
                "tile_payload": "SV2T v2 mixed OSM line, polygon and point features clipped/assigned to 500 m cells",
                "tile_count": int(cell_count),
                "feature_count": int(road_count),
                "line_feature_count": int(handler.line_features),
                "polygon_feature_count": int(handler.polygon_features),
                "point_feature_count": int(handler.point_features),
                "road_fragment_count": int(handler.line_features),
                "source_pbf": pbf.name,
                "source_pbf_sha256": "0" * 64,
                "source_bounds_wsen": bounds,
                "osm_attribution": "© OpenStreetMap contributors",
                "osm_license": "Open Database License (ODbL) 1.0",
                "retention_note": "The complete source PBF is embedded byte-for-byte. The metric grid contains tagged OSM line ways, closed polygon ways and tagged point objects. OSM relations and tags not converted to grid features remain preserved in the embedded source PBF.",
            }
            manifest_bytes = json.dumps(manifest, ensure_ascii=False,
                                        separators=(",", ":")).encode("utf-8")
            fd, tmp_name = tempfile.mkstemp(prefix=output.name + ".", suffix=".tmp",
                                           dir=output.parent)
            os.close(fd)
            tmp = Path(tmp_name)
            try:
                with tmp.open("w+b") as out:
                    out.write(b"\0" * HEADER_SIZE)
                    manifest_off = out.tell()
                    out.write(manifest_bytes)
                    while out.tell() % 8:
                        out.write(b"\0")
                    index_off = out.tell()
                    out.write(b"\0" * (cell_count * ENTRY_SIZE))
                    tile_data_off = out.tell()

                    entries = []
                    total_tile_bytes = 0
                    total_records = 0
                    cells = db.execute(
                        "SELECT gx,gy,COUNT(*) FROM fragments GROUP BY gx,gy ORDER BY gx,gy")
                    for gx, gy, count in cells:
                        payload = bytearray(TILE_HEADER.pack(b"SV2T", 2, int(count)))
                        rows = db.execute(
                            "SELECT way_id,feature_type,style,oneway,class_name,name,points "
                            "FROM fragments WHERE gx=? AND gy=? "
                            "ORDER BY feature_type, "
                            "CASE WHEN feature_type=1 THEN style "
                            "WHEN feature_type=2 THEN CASE style WHEN 3 THEN 0 WHEN 1 THEN 1 WHEN 2 THEN 2 WHEN 5 THEN 3 ELSE 4 END "
                            "ELSE CASE style WHEN 1 THEN 0 WHEN 2 THEN 1 ELSE 2 END END, "
                            "CASE WHEN name<>'' THEN 0 ELSE 1 END, rowid", (gx, gy))
                        for way_id, feature_type, style, oneway, class_name, name, points in rows:
                            cls = utf8_prefix(str(class_name), 63)
                            nm = utf8_prefix(str(name), 95)
                            point_count = len(points) // 4
                            minimum = 1 if feature_type == 3 else (3 if feature_type == 2 else 2)
                            if point_count < minimum or point_count > MAX_POINTS or len(points) != point_count * 4:
                                raise SystemExit(f"Invalid feature payload in grid cell {gx},{gy}")
                            payload += RECORD_HEADER.pack(int(way_id), int(feature_type),
                                                           int(style), int(oneway),
                                                           point_count, len(cls), len(nm))
                            payload += cls
                            payload += nm
                            payload += points
                        if len(payload) > MAX_CELL_BYTES:
                            raise SystemExit(
                                f"Grid cell ({gx},{gy}) is {len(payload):,} bytes, "
                                f"above firmware limit {MAX_CELL_BYTES:,}.")
                        offset = out.tell() - tile_data_off
                        out.write(payload)
                        crc = zlib.crc32(payload) & 0xFFFFFFFF
                        entries.append((int(gx), int(gy), offset, len(payload), crc, int(count)))
                        total_tile_bytes += len(payload)
                        total_records += int(count)
                    if len(entries) != cell_count:
                        raise SystemExit(f"Cell count mismatch: expected {cell_count}, wrote {len(entries)}")

                    pbf_off = out.tell()
                    pbf_hash = hashlib.sha256()
                    pbf_len = 0
                    with pbf.open("rb") as src:
                        for chunk in iter(lambda: src.read(8 * 1024 * 1024), b""):
                            out.write(chunk)
                            pbf_hash.update(chunk)
                            pbf_len += len(chunk)

                    manifest["source_pbf_sha256"] = pbf_hash.hexdigest()
                    new_manifest = json.dumps(manifest, ensure_ascii=False,
                                              separators=(",", ":")).encode("utf-8")
                    if len(new_manifest) != len(manifest_bytes):
                        raise SystemExit("Manifest size changed unexpectedly; rebuild required.")
                    out.seek(manifest_off)
                    out.write(new_manifest)

                    for i, entry in enumerate(entries):
                        out.seek(index_off + i * ENTRY_SIZE)
                        out.write(ENTRY.pack(*entry))

                    total_size = out.seek(0, os.SEEK_END)
                    if total_size > MAX_SAFE_BYTES and not args.allow_over_2gb:
                        raise SystemExit(
                            f"Package is {total_size:,} bytes, above the 1.9 GB "
                            "budget for a nominal 2 GB card. No source data was removed.")
                    header = HEADER.pack(
                        MAGIC, VERSION, HEADER_SIZE, cell_count, ENTRY_SIZE,
                        manifest_off, len(new_manifest), index_off, tile_data_off,
                        total_tile_bytes, pbf_off, pbf_len, *bounds)
                    out.seek(0)
                    out.write(header)
                    out.write(b"\0" * (HEADER_SIZE - len(header)))
                    out.flush()
                    os.fsync(out.fileno())
                os.replace(tmp, output)
            finally:
                if tmp.exists():
                    tmp.unlink()
        finally:
            db.close()

    print(f"Created: {output}")
    print(f"Package bytes: {output.stat().st_size:,}")
    print(f"500 m grid cells: {cell_count:,}; features: {total_records:,}")
    print(f"Lines: {handler.line_features:,}; polygons: {handler.polygon_features:,}; points: {handler.point_features:,}")
    print(f"Grid payload bytes: {total_tile_bytes:,}")
    print(f"Embedded source PBF bytes: {pbf_len:,}")
    print(f"Source PBF SHA-256: {pbf_hash.hexdigest()}")

def verify(path: Path) -> None:
    size = path.stat().st_size
    with path.open("rb") as f:
        raw = f.read(HEADER_SIZE)
        if len(raw) != HEADER_SIZE:
            raise SystemExit("File too small.")
        values = HEADER.unpack(raw[:HEADER.size])
        (magic, version, header_size, cell_count, entry_size,
         manifest_off, manifest_len, index_off, tile_data_off,
         tile_data_len, pbf_off, pbf_len, *bounds) = values
        if magic != MAGIC or version != VERSION or header_size != HEADER_SIZE or entry_size != ENTRY_SIZE:
            raise SystemExit("Invalid/unsupported SNAV v2 header.")
        if not (HEADER_SIZE <= manifest_off and manifest_off + manifest_len <= index_off):
            raise SystemExit("Invalid manifest offsets.")
        if index_off + cell_count * entry_size > tile_data_off:
            raise SystemExit("Grid index overlaps tile data.")
        if tile_data_off + tile_data_len != pbf_off or pbf_off + pbf_len != size:
            raise SystemExit("Invalid tile/PBF section offsets.")
        f.seek(manifest_off)
        manifest = json.loads(f.read(manifest_len))
        if manifest.get("container_version") != 2 or manifest.get("grid_size_m") != GRID_METERS:
            raise SystemExit("Manifest does not describe a 500 m SNAV v2 grid.")
        previous = None
        records_total = 0
        line_total = polygon_total = point_total = 0
        for i in range(cell_count):
            f.seek(index_off + i * entry_size)
            item = f.read(entry_size)
            if len(item) != entry_size:
                raise SystemExit("Truncated grid index.")
            gx, gy, offset, length, crc, record_count = ENTRY.unpack(item)
            key = (gx, gy)
            if previous is not None and key <= previous:
                raise SystemExit("Grid index is not strictly sorted.")
            previous = key
            if length < TILE_HEADER.size or offset + length > tile_data_len or length > MAX_CELL_BYTES:
                raise SystemExit(f"Invalid cell payload extent at {key}.")
            f.seek(tile_data_off + offset)
            payload = f.read(length)
            if len(payload) != length or (zlib.crc32(payload) & 0xFFFFFFFF) != crc:
                raise SystemExit(f"Grid-cell CRC mismatch at {key}.")
            tile_magic, tile_version, payload_count = TILE_HEADER.unpack_from(payload)
            if tile_magic != b"SV2T" or tile_version != 2 or payload_count != record_count:
                raise SystemExit(f"Grid-cell payload header mismatch at {key}.")
            pos = TILE_HEADER.size
            for _ in range(record_count):
                if pos + RECORD_HEADER.size > len(payload):
                    raise SystemExit(f"Truncated feature record at {key}.")
                way_id, feature_type, style, oneway, point_count, class_len, name_len = RECORD_HEADER.unpack_from(payload, pos)
                pos += RECORD_HEADER.size
                minimum = 1 if feature_type == 3 else (3 if feature_type == 2 else 2)
                needed = class_len + name_len + point_count * 4
                if feature_type not in (1, 2, 3) or point_count < minimum or point_count > MAX_POINTS or pos + needed > len(payload):
                    raise SystemExit(f"Invalid OSM feature geometry at {key}.")
                if feature_type == 1: line_total += 1
                elif feature_type == 2: polygon_total += 1
                else: point_total += 1
                pos += class_len + name_len
                for _ in range(point_count):
                    x, y = struct.unpack_from("<HH", payload, pos)
                    pos += 4
                    if x > 50000 or y > 50000:
                        raise SystemExit(f"Point outside 500 m cell at {key}.")
            if pos != len(payload):
                raise SystemExit(f"Unexpected trailing bytes in grid cell {key}.")
            records_total += record_count

        f.seek(pbf_off)
        h = hashlib.sha256()
        remaining = pbf_len
        while remaining:
            chunk = f.read(min(8 * 1024 * 1024, remaining))
            if not chunk:
                raise SystemExit("Truncated embedded PBF.")
            h.update(chunk)
            remaining -= len(chunk)
        if h.hexdigest() != manifest.get("source_pbf_sha256"):
            raise SystemExit("Embedded PBF SHA-256 mismatch.")
        expected_counts = {
            "feature_count": records_total,
            "line_feature_count": line_total,
            "polygon_feature_count": polygon_total,
            "point_feature_count": point_total,
            "road_fragment_count": line_total,
        }
        for key, actual in expected_counts.items():
            if manifest.get(key) != actual:
                raise SystemExit(f"Manifest {key} mismatch: expected {actual}, got {manifest.get(key)}.")
        print(json.dumps({
            "valid": True, "version": version, "grid_size_m": GRID_METERS,
            "grid_cells": cell_count, "features": records_total,
            "lines": line_total, "polygons": polygon_total, "points": point_total,
            "tile_data_bytes": tile_data_len, "pbf_bytes": pbf_len,
            "file_bytes": size, "source_bounds_wsen": bounds,
            "source_pbf_sha256": h.hexdigest(),
        }, ensure_ascii=False, indent=2))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    p = sub.add_parser("build")
    p.add_argument("--pbf", required=True)
    p.add_argument("--output", default="smartnav_map_data.snav")
    p.add_argument("--allow-over-2gb", action="store_true")
    p.set_defaults(func=build)
    v = sub.add_parser("verify")
    v.add_argument("package", type=Path)
    v.set_defaults(func=lambda a: verify(a.package))
    args = parser.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()
