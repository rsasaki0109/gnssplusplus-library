#!/usr/bin/env python3
"""Fetch the PLATEAU building meshes around a point and cut out their LOD1 solids.

A PLATEAU CityGML release is one zip of several hundred MB per ward or city.
This reads only the zip's directory and the `udx/bldg/<mesh>_bldg_6697_op.gml`
members of the third-level (1 km) meshes that a circle of --radius metres
around --center touches, with HTTP range requests, then runs
extract_plateau_lod1.py on them:

  fetch_plateau_area.py <citygml zip URL> out.gml --center 35.6595 139.7005 --radius 250

Several zips can be given (wards a drive crosses; a mesh on a ward boundary is
in each ward's zip with that ward's buildings). With --route the meshes are
those within --radius of a drive (CSV, latitude and longitude in columns 3
and 4, e.g. a PPC reference.csv) and the buildings are cut to that corridor;
--bridges also reads the udx/brid meshes (elevated roads block signals):

  fetch_plateau_area.py <chuo-ku zip> <koto-ku zip> tokyo.gml \\
      --route PPC-Dataset/tokyo/run*/reference.csv --radius 300 --bridges

--lod2 keeps the LOD2 building surfaces as well (several times larger).

Each mesh is cut down as soon as it is read, so only one raw mesh is on disk
at a time.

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
    ap.add_argument("paths", nargs="+", metavar="URL... OUTPUT", help="PLATEAU CityGML zip URL(s), then the output")
    where = ap.add_mutually_exclusive_group(required=True)
    where.add_argument("--center", nargs=2, type=float, metavar=("LAT", "LON"))
    where.add_argument("--route", type=Path, nargs="+", metavar="CSV")
    ap.add_argument("--radius", type=float, default=250.0,
                    help="metres around --center or around the --route (default 250)")
    ap.add_argument("--bridges", action="store_true", help="also read the bridge (udx/brid) meshes")
    ap.add_argument("--lod2", action="store_true",
                    help="also keep the LOD2 wall, roof and installation surfaces (see extract_plateau_lod1.py)")
    ap.add_argument("--keep", type=Path, help="directory to keep the downloaded mesh files in")
    args = ap.parse_args()
    if len(args.paths) < 2:
        ap.error("give at least one zip URL and the output file")
    urls, output = args.paths[:-1], Path(args.paths[-1])

    extractor = Path(__file__).with_name("extract_plateau_lod1.py")
    if args.center:
        lat, lon = args.center
        wanted = meshes_around(lat, lon, args.radius)
        where_args = ["--center", str(lat), str(lon)]
    else:
        sys.path.insert(0, str(extractor.parent))
        from extract_plateau_lod1 import read_route
        points = read_route(args.route)
        codes: set[str] = set()
        last = None
        for p in points:  # a mesh set every ~radius/2 along the drive
            if last is None or math.hypot((p[0] - last[0]) * 111_320.0,
                                          (p[1] - last[1]) * 111_320.0 * math.cos(math.radians(p[0]))) \
                    > args.radius / 2:
                codes.update(meshes_around(p[0], p[1], args.radius))
                last = p
        wanted = sorted(codes)
        where_args = ["--route", *map(str, args.route)]
    print("meshes:", " ".join(wanted))
    kinds = ["bldg", "brid"] if args.bridges else ["bldg"]

    with tempfile.TemporaryDirectory() as tmp:
        cuts = []
        for k, url in enumerate(urls):
            archive = zipfile.ZipFile(io.BufferedReader(HttpRangeFile(url), buffer_size=1 << 20))
            members = {}
            for info in archive.infolist():
                name = info.filename.rsplit("/", 1)[-1]
                for kind in kinds:
                    if f"/{kind}/" in info.filename and name.endswith(f"_{kind}_6697_op.gml"):
                        members[(name.split("_", 1)[0], kind)] = info.filename
            for code in wanted:
                for kind in kinds:
                    if (code, kind) not in members:
                        continue
                    raw_dir = args.keep or Path(tmp)
                    raw_dir.mkdir(parents=True, exist_ok=True)
                    raw = raw_dir / f"{k}_{members[(code, kind)].rsplit('/', 1)[-1]}"
                    if not raw.exists():
                        with archive.open(members[(code, kind)]) as src:
                            raw.write_bytes(src.read())
                    print(f"fetched {url.rsplit('/', 1)[-1]}:{members[(code, kind)]} ({raw.stat().st_size / 1e6:.1f} MB)")
                    cut = Path(tmp) / f"cut_{k}_{code}_{kind}.gml"
                    subprocess.run([sys.executable, str(extractor), str(raw), str(cut), *where_args,
                                    "--radius", str(args.radius), *(["--lod2"] if args.lod2 else [])], check=True)
                    cuts.append(cut)
                    if not args.keep:
                        raw.unlink()
        if not cuts:
            sys.exit("no building mesh there")
        subprocess.run([sys.executable, str(extractor), *map(str, cuts), str(output), *where_args,
                        "--radius", str(args.radius), *(["--lod2"] if args.lod2 else [])], check=True)


if __name__ == "__main__":
    main()
