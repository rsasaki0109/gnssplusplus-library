#!/usr/bin/env python3
"""Cut the attitude videos of this folder into a reel of about one minute.

    python3 scripts/promo/render_attitude_reel.py --clips <folder> --output attitude_reel.mp4

Nothing is solved or drawn anew but the headlines and the end card.  --opening puts the output of render_attitude_opening.py
in front instead of a title.  <folder> holds the outputs, 1920x1080 at 30 fps, of render_attitude.py
(attitude.mp4), render_wrong_start.py, render_standing_heading.py, render_tunnel_exit.py, render_antenna_pointing.py,
render_drone_attitude.py and render_real_antennas.py, each named like its script.  --without leaves a chapter out: no licence was found for
SmartPNT-MSF, the data of wrong_start, so a version to publish is made with `--without wrong_start`.  Needs Pillow and ffmpeg with libx264.
"""

from __future__ import annotations

import argparse
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

from PIL import Image, ImageDraw

sys.path.insert(0, str(Path(__file__).resolve().parent))

from render_lost_heading import FPS, H, W, centre  # noqa: E402
from render_montage import BG, FG, MUTED, font  # noqa: E402

GOOD, BAD = (72, 226, 190), (255, 122, 92)
CARD_S, FADE_S = 1.7, 0.2  # headline over the blurred seconds before a cut
# headline, line below, clip, (from, to) seconds in it
CHAPTERS = (
    ("A parked car has no heading", "GNSS says where, not which way. It has to move first", "attitude", ((12.2, 17.0),)),
    ("One wrong velocity points it the wrong way", "65° off at the start, 2.3 km off when the outage ends", "wrong_start", ((10.4, 16.0), (40.4, 46.7))),
    ("Standing still is hard as well", "Noisy gyros turn a car that waits", "standing_heading", ((28.5, 34.5),)),
    ("In a tunnel the slope decides the position", "A wrong tilt turns gravity into speed", "tunnel_exit", ((9.5, 17.2),)),
    ("What it is good for", "Keep a dish on a satellite from a moving car. Real drive, simulated antenna", "antenna_pointing", ((23.0, 30.0),)),
    ("More antennas, no need to move", "A drone reads its tilt from the radio waves. Simulated flight and signals", "drone_attitude", ((16.5, 23.5),)),
    ("The same with real antennas", "A board on a turntable, a real recording without IMU. It also found a fault", "real_antennas", ((5.0, 9.2), (34.8, 40.3))),
)
DATA = {"attitude": "PPC-Dataset (MIT, Taro Suzuki)", "tunnel_exit": "PPC-Dataset (MIT, Taro Suzuki)",
        "antenna_pointing": "PPC-Dataset (MIT, Taro Suzuki)", "wrong_start": "SmartPNT-MSF",
        "standing_heading": "UrbanNav (MIT, PolyU IPNL)",
        "real_antennas": "F. Kapralov and A. Kozlov, Sensors 2025, 25(21):6761 (CC BY 4.0, thinned out)"}


def card(path: Path, lines: list[tuple]) -> None:
    img = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(img, "RGBA")
    for y, text, weight, size, colour in lines:
        centre(d, y, text, font(weight, size), colour + (255,))
    img.save(path)


def headline(path: Path, text: str, below: str, colour: tuple) -> None:
    """The headline on a see-through picture."""
    img = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    d = ImageDraw.Draw(img)
    centre(d, 420, text, font("bold", 84), FG + (255,))
    centre(d, 550, below, font("bold", 38), colour + (255,))
    img.save(path)


def end_lines(chapters: list[tuple]) -> list[tuple]:
    data = ", ".join(dict.fromkeys(DATA[c[2]] for c in chapters if c[2] in DATA))
    return [(130, "Roll, pitch and heading with libgnss++", "bold", 68, FG),
            (300, "gnss fuse ... --preset vehicle-attitude", "bold", 38, GOOD),
            (356, "for road vehicles; passed a test on 11 drives it was not tuned on", "regular", 27, MUTED),
            (430, "gnss fuse ... --preset vehicle-attitude-outage", "bold", 38, GOOD),
            (486, "for tunnels too; experimental, not yet tested on new data", "regular", 27, MUTED),
            (560, "gnss multi-antenna", "bold", 38, GOOD),
            (616, "attitude from the carrier phases of several antennas; " + ("simulated flights and one real recording on the ground, not in flight"
             if any(c[2] == "real_antennas" for c in chapters) else "shown on simulated flights"), "regular", 27, MUTED),
            (720, "The drives were picked because they show the effect well, and the outages marked in red are simulated.", "regular", 26, (190, 199, 214)),
            (756, "Each clip compares the settings of its time. There are drives on which the newer options are worse.", "regular", 26, (190, 199, 214)),
            (860, "github.com/rsasaki0109/gnssplusplus-library", "bold", 34, FG),
            (H - 60, f"Data: {data}. Solved and drawn with libgnss++.", "regular", 20, MUTED)]


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--clips", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--opening", type=Path, help="video to start with, 1920x1080 at 30 fps")
    parser.add_argument("--without", action="append", default=[], choices=[c[2] for c in CHAPTERS], help="leave this chapter out")
    args = parser.parse_args()
    chapters = [c for c in CHAPTERS if c[2] not in args.without]
    if shutil.which("ffmpeg") is None:
        raise SystemExit("ffmpeg not found")
    with tempfile.TemporaryDirectory() as folder:
        inputs, filters, used = [], [], 0

        def add(source: list[str], length: float) -> None:
            nonlocal used
            n = len(filters)
            inputs.extend(source)
            used += 1
            filters.append(f"[{used - 1}:v]fps={FPS},format=yuv420p,setsar=1,setpts=PTS-STARTPTS,fade=in:st=0:d={FADE_S},"
                           f"fade=out:st={length - FADE_S:.3f}:d={FADE_S}[v{n}]")

        def add_card(name: str, lines: list[tuple], length: float) -> None:
            path = Path(folder) / f"{name}.png"
            card(path, lines)
            add(["-loop", "1", "-framerate", str(FPS), "-t", f"{length}", "-i", str(path)], length)

        def add_chapter(i: int, text: str, below: str, colour: tuple, clip: Path, begin: float, end: float) -> None:
            """The clip from CARD_S before the cut: blurred under the headline, then it comes into focus."""
            nonlocal used
            n, length, path = len(filters), end - begin + CARD_S, Path(folder) / f"c{i}.png"
            headline(path, text, below, colour)
            inputs.extend(["-ss", f"{begin - CARD_S}", "-t", f"{length}", "-i", str(clip),
                           "-loop", "1", "-framerate", str(FPS), "-t", f"{CARD_S}", "-i", str(path)])
            filters.append(
                f"[{used}:v]fps={FPS},setsar=1,setpts=PTS-STARTPTS,split[s{n}][b{n}];"
                f"[b{n}]trim=duration={CARD_S},scale=480:270,gblur=sigma=9,scale={W}:{H},eq=brightness=-0.03:saturation=1.5,"
                f"format=yuva420p,fade=out:st={CARD_S - 0.35}:d=0.35:alpha=1[d{n}];"
                f"[{used + 1}:v]format=yuva444p,fade=in:st=0:d=0.2:alpha=1,fade=out:st={CARD_S - 0.35}:d=0.3:alpha=1[t{n}];"
                f"[s{n}][d{n}]overlay=eof_action=pass[u{n}];[u{n}][t{n}]overlay=eof_action=pass,format=yuv420p,"
                f"fade=in:st=0:d=0.1,fade=out:st={length - 0.1:.3f}:d=0.1[v{n}]")
            used += 2

        if args.opening:
            inputs.extend(["-i", str(args.opening)])
            filters.append(f"[0:v]fps={FPS},format=yuv420p,setsar=1,setpts=PTS-STARTPTS[v0]")
            used = 1
        else:
            add_card("title", [(350, "Which way does it point?", "bold", 110, FG),
                               (510, "Roll, pitch and heading from GNSS and an IMU", "regular", 44, GOOD)], 3.0)
        for i, (text, below, clip, cuts) in enumerate(chapters):
            path, colour = args.clips / f"{clip}.mp4", BAD if clip in ("wrong_start", "standing_heading", "tunnel_exit") else GOOD
            add_chapter(i, text, below, colour, path, *cuts[0])
            for begin, end in cuts[1:]:
                add(["-ss", f"{begin}", "-t", f"{end - begin}", "-i", str(path)], end - begin)
        add_card("end", end_lines(chapters), 8.0)
        joined = "".join(f"[v{n}]" for n in range(len(filters)))
        graph = ";".join(filters) + f";{joined}concat=n={len(filters)}:v=1:a=0[out]"
        args.output.parent.mkdir(parents=True, exist_ok=True)
        return subprocess.run(["ffmpeg", "-v", "error", "-y", *inputs, "-filter_complex", graph, "-map", "[out]", "-c:v", "libx264",
                               "-crf", "20", "-preset", "medium", "-movflags", "+faststart", str(args.output)], check=False).returncode


if __name__ == "__main__":
    raise SystemExit(main())
