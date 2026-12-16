#!/usr/bin/env python3
"""Fetch the PLATEAU building meshes around a point and cut out their LOD1 solids.

A PLATEAU CityGML release is one zip of several hundred MB per ward or city.
This reads only the zip's directory and the `udx/bldg/<mesh>_bldg_6697_op.gml`
members of the third-level (1 km) meshes that a circle of --radius metres
around --center touches, with HTTP range requests, then runs
extract_plateau_lod1.py on them:

  fetch_plateau_area.py <citygml zip URL> out.gml --center 35.6595 139.7005 --radius 250

The zip URLs are on the G空間情報センター dataset pages of Project PLATEAU
(for example https://www.geospatial.jp/ckan/dataset/plateau-13113-shibuya-ku-2023,
"CityGML" resource). --keep <dir> keeps the downloaded mesh files.

Source data: Project PLATEAU, MLIT (CC BY 4.0).
"""
from __future__ import annotations

import argparse
import io
import math
import subprocess
import sys
import tempfile
import urllib.request
import zipfile
from pathlib import Path


class HttpRangeFile(io.RawIOBase):
    """A read-only, seekable file over HTTP range requests."""

    def __init__(self, url: str) -> None:
        self.url = url
        with urllib.request.urlopen(urllib.request.Request(url, method="HEAD")) as r:
            self.size = int(r.headers["Content-Length"])
        self.pos = 0

    def seekable(self) -> bool:
        return True

    def readable(self) -> bool:
        return True

    def tell(self) -> int:
        return self.pos

    def seek(self, offset: int, whence: int = 0) -> int:
        base = {0: 0, 1: self.pos, 2: self.size}[whence]
        self.pos = base + offset
        return self.pos

    def readinto(self, buffer) -> int:  # type: ignore[override]
        n = len(buffer)
        if n == 0 or self.pos >= self.size:
            return 0
        end = min(self.size, self.pos + n) - 1
        request = urllib.request.Request(self.url, headers={"Range": f"bytes={self.pos}-{end}"})
        with urllib.request.urlopen(request) as r:
            data = r.read()
        buffer[: len(data)] = data
        self.pos += len(data)
        return len(data)


def mesh3(lat: float, lon: float) -> str:
    """Japanese standard third-level mesh code (30" x 45") of a point."""
    p, a = divmod(lat * 60.0, 40.0)        # first level: 40' of latitude
    q, b = divmod(a, 5.0)                   # second level: 5'
    r, _ = divmod(b * 60.0, 30.0)           # third level: 30"
    u = int(lon - 100.0)
    f = lon - 100.0 - u
    v, c = divmod(f * 60.0, 7.5)            # second level: 7.5'
    w, _ = divmod(c * 60.0, 45.0)           # third level: 45"
    return f"{int(p):02d}{u:02d}{int(q)}{int(v)}{int(r)}{int(w)}"


def meshes_around(lat: float, lon: float, radius_m: float) -> list[str]:
    m_lat = 111_320.0
    m_lon = 111_320.0 * math.cos(math.radians(lat))
    codes = set()
    steps = 8
    for i in range(-steps, steps + 1):
        for j in range(-steps, steps + 1):
            dn = radius_m * i / steps
            de = radius_m * j / steps
            if math.hypot(dn, de) <= radius_m + 1e-6:
                codes.add(mesh3(lat + dn / m_lat, lon + de / m_lon))
    return sorted(codes)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("url", help="PLATEAU CityGML zip URL")
    ap.add_argument("output", type=Path)
    ap.add_argument("--center", nargs=2, type=float, metavar=("LAT", "LON"), required=True)
    ap.add_argument("--radius", type=float, default=250.0, help="metres around --center (default 250)")
    ap.add_argument("--keep", type=Path, help="directory to keep the downloaded mesh files in")
    args = ap.parse_args()

    lat, lon = args.center
    wanted = meshes_around(lat, lon, args.radius)
    print("meshes:", " ".join(wanted))
    archive = zipfile.ZipFile(io.BufferedReader(HttpRangeFile(args.url), buffer_size=1 << 20))
    members = {}
    for info in archive.infolist():
        name = info.filename.rsplit("/", 1)[-1]
        if "/bldg/" in info.filename and name.endswith("_bldg_6697_op.gml"):
            members[name.split("_", 1)[0]] = info.filename
    missing = [code for code in wanted if code not in members]
    if missing:
        print("not in the archive (no buildings there):", " ".join(missing))

    with tempfile.TemporaryDirectory() as tmp:
        folder = args.keep or Path(tmp)
        folder.mkdir(parents=True, exist_ok=True)
        sources = []
        for code in wanted:
            if code not in members:
                continue
            target = folder / members[code].rsplit("/", 1)[-1]
            if not target.exists():
                with archive.open(members[code]) as src:
                    target.write_bytes(src.read())
                print(f"fetched {members[code]} ({target.stat().st_size / 1e6:.1f} MB)")
            sources.append(target)
        if not sources:
            sys.exit("no building mesh around that point")
        extractor = Path(__file__).with_name("extract_plateau_lod1.py")
        subprocess.run([sys.executable, str(extractor), *map(str, sources), str(args.output),
                        "--center", str(lat), str(lon), "--radius", str(args.radius)], check=True)


if __name__ == "__main__":
    main()
