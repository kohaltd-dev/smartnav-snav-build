# SmartNav SNAV v2 map builder

Standalone build repository for the SmartNav full-Vietnam offline map package.

## Package design

- 500 m × 500 m metric grid using spherical Azimuthal Equidistant projection centered at 16°N, 106°E.
- SNAVPKG container v2 with SV2T v2 tile payloads.
- Tagged OSM line features (roads, waterways, railways, aeroways, boundaries and other tagged lines).
- Polygon outer rings from closed ways and assembled multipolygon relations.
- Tagged OSM nodes such as POIs.
- The complete source Vietnam OSM PBF is embedded byte-for-byte in the package.
- Each cell payload is CRC32-checked; embedded PBF is SHA-256-checked by the verifier.

## Local build (macOS / Linux)

Python 3.10+ and PyOsmium are required.

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install osmium

curl -fL https://download.geofabrik.de/asia/vietnam-latest.osm.pbf -o vietnam-latest.osm.pbf
curl -fL https://download.geofabrik.de/asia/vietnam-latest.osm.pbf.md5 -o vietnam-latest.osm.pbf.md5

python - <<'PY'
import hashlib, re
from pathlib import Path
p = Path("vietnam-latest.osm.pbf")
expected = re.search(r"\b[0-9a-fA-F]{32}\b", Path(str(p) + ".md5").read_text())
if not expected:
    raise SystemExit("Could not parse Geofabrik MD5 file")
h = hashlib.md5()
with p.open("rb") as f:
    for chunk in iter(lambda: f.read(8 * 1024 * 1024), b""):
        h.update(chunk)
actual = h.hexdigest()
print("expected:", expected.group(0).lower())
print("actual:  ", actual)
if actual != expected.group(0).lower():
    raise SystemExit("PBF checksum mismatch")
print("PBF checksum OK")
PY

python tools/snav/snav_pack.py build \
  --pbf vietnam-latest.osm.pbf \
  --output smartnav_map_data_v3.snav

python tools/snav/snav_pack.py verify smartnav_map_data_v3.snav
python -m unittest discover -s tools/snav -p "test_*.py"
shasum -a 256 smartnav_map_data_v3.snav
```

The builder refuses packages larger than 1,900,000,000 bytes by default. It does not drop source data to force a fit; use a larger SD card if necessary.

## GitHub Actions

The workflow downloads the latest public Vietnam PBF, checks its MD5, runs unit tests, builds the package, verifies all grid cells and the embedded PBF SHA-256, then uploads one uncompressed Actions artifact named `smartnav-map-data-snav-v3`. It intentionally does not split the package into fixed-size parts.

Artifacts are retained for one day to minimize storage use. Download the artifact from the workflow run's **Artifacts** section.

## OSM attribution and licence

© OpenStreetMap contributors. OpenStreetMap-derived data is licensed under the Open Database License (ODbL) 1.0. Keep attribution and licence notices with the package and in the SmartNav app.

The package preserves the complete source PBF. The derived display grid includes outer polygon rings but does not currently represent multipolygon inner-ring holes as cut-outs; these source details remain preserved in the embedded PBF.
