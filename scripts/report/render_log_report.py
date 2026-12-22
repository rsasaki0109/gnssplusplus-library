#!/usr/bin/env python3
"""Render log_diagnosis.py output as a three-page Japanese report (HTML).

    render_log_report.py --dir report --title "..." [--sample-note "..."] \\
        [--font-dir <@fontsource/noto-sans-jp/files>]
    node scripts/report/print_pdf.mjs report/report.html report/report.pdf

Pages: 1 conclusion and map, 2 stretches not to use, 3 check against the
reference (only when the diagnosis has one) and method. The map background is
the GSI pale map (tiles cached in <dir>/tiles).
"""

import argparse
import base64
import csv
import html
import io
import json
import math
import urllib.request
from pathlib import Path

from PIL import Image

COLOR = {"A": "#1f6fd6", "B": "#d99400", "C": "#d03b3b"}
NAME = {"A": "信用できる", "B": "要注意", "C": "使わない"}
USE = {"A": "評価や地図づくりの基準に使える", "B": "大まかな位置の確認まで", "C": "別の方法で補うか、除外する"}
CAUSE = {"blocked": "建物・高架の死角", "few_satellites": "受信できた衛星が少ない", "unknown": "特定できず"}
ZOOM = 17


def mmss(s):
    return f"{int(s) // 60}:{int(s) % 60:02d}"


def world(lat, lon):
    n = 256 * 2 ** ZOOM
    return (lon + 180) / 360 * n, (1 - math.asinh(math.tan(math.radians(lat))) / math.pi) / 2 * n


def basemap(cache, box):
    x0, y0, x1, y1 = box
    tx0, ty0, tx1, ty1 = int(x0 // 256), int(y0 // 256), int(x1 // 256), int(y1 // 256)
    img = Image.new("RGB", ((tx1 - tx0 + 1) * 256, (ty1 - ty0 + 1) * 256), "#eef1f4")
    cache.mkdir(exist_ok=True)
    for tx in range(tx0, tx1 + 1):
        for ty in range(ty0, ty1 + 1):
            path = cache / f"{ZOOM}_{tx}_{ty}.png"
            if not path.exists():
                url = f"https://cyberjapandata.gsi.go.jp/xyz/pale/{ZOOM}/{tx}/{ty}.png"
                try:
                    path.write_bytes(urllib.request.urlopen(url, timeout=30).read())
                except urllib.error.HTTPError as e:
                    if e.code != 404:  # no tile over open sea
                        raise
                    continue
            img.paste(Image.open(path).convert("RGB"), ((tx - tx0) * 256, (ty - ty0) * 256))
    img = img.crop((int(x0 - tx0 * 256), int(y0 - ty0 * 256), int(x1 - tx0 * 256), int(y1 - ty0 * 256)))
    img = Image.blend(img, Image.new("RGB", img.size, "white"), 0.35)
    buf = io.BytesIO()
    img.save(buf, "JPEG", quality=88)
    return base64.b64encode(buf.getvalue()).decode()


def track_map(rows, bad, cache, aspect):
    pts = [(*world(float(r["lat_deg"]), float(r["lon_deg"])), r["grade"], float(r["elapsed_s"]))
           for r in rows if r["lat_deg"]]
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    cx, cy = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
    w = max(max(xs) - min(xs), (max(ys) - min(ys)) * aspect) * 1.12
    h = w / aspect
    x0, y0 = cx - w / 2, cy - h / 2
    u = w / 1000  # one unit = 1/1000 of the width
    img = basemap(cache, (x0, y0, x0 + w, y0 + h))
    out = [f'<svg viewBox="0 0 1000 {1000 / aspect:.0f}" class="map">'
           f'<image href="data:image/jpeg;base64,{img}" width="1000" height="{1000 / aspect:.0f}" preserveAspectRatio="none"/>']
    lines, prev = [], None
    for x, y, g, t in pts:
        q = f"{(x - x0) / u:.1f},{(y - y0) / u:.1f}"
        if prev and prev[0] == g and t - prev[1] <= 1.0:
            lines[-1][1].append(q)
        else:
            lines.append((g, [q]))
        prev = (g, t)
    for g in "CBA":
        d = "".join(f'<polyline points="{" ".join(p if len(p) > 1 else p * 2)}"/>' for k, p in lines if k == g)
        out.append(f'<g fill="none" stroke-linecap="round" stroke-linejoin="round">'
                   f'<g stroke="#fff" stroke-width="9">{d}</g><g stroke="{COLOR[g]}" stroke-width="5.5">{d}</g></g>')
    placed = []
    for i, s in enumerate(bad, 1):
        la, lo = s["path"][len(s["path"]) // 2]
        wx, wy = world(la, lo)
        px, py = (wx - x0) / u, (wy - y0) / u
        # First free label position around the stretch, so that pins do not overlap.
        options = [(px + r * math.cos(a * math.pi / 6), py + r * math.sin(a * math.pi / 6))
                   for r in (34, 52, 74, 100) for a in (9, 3, 0, 6, 10, 8, 2, 4, 11, 7, 1, 5)]
        qx, qy = next((q for q in options if all(math.dist(q, k) > 36 for k in placed)), options[0])
        placed.append((qx, qy))
        out.append(f'<line x1="{px:.0f}" y1="{py:.0f}" x2="{qx:.0f}" y2="{qy:.0f}" stroke="#111b2b" stroke-width="2"/>'
                   f'<circle cx="{qx:.0f}" cy="{qy:.0f}" r="16" fill="#111b2b" stroke="#fff" stroke-width="2"/>'
                   f'<text x="{qx:.0f}" y="{qy + 6.5:.0f}" text-anchor="middle" font-size="19" fill="#fff">{i}</text>')
    lat = math.radians(float(next(r["lat_deg"] for r in rows if r["lat_deg"])))
    bar = 200 / (40075016.7 * math.cos(lat) / (256 * 2 ** ZOOM)) / u
    y = 1000 / aspect - 26
    out.append(f'<rect x="18" y="{y - 26:.0f}" width="{bar + 28:.0f}" height="40" fill="#fff" opacity=".9" rx="5"/>'
               f'<path d="M32 {y - 6:.0f}v8h{bar:.0f}v-8" fill="none" stroke="#111b2b" stroke-width="2.5"/>'
               f'<text x="{32 + bar / 2:.0f}" y="{y - 6:.0f}" text-anchor="middle" font-size="17">200 m</text></svg>')
    return "".join(out)


def spans(rows):
    out = []
    for r in rows:
        t = float(r["elapsed_s"])
        if out and out[-1][0] == r["grade"]:
            out[-1][2] = t + 0.1
        else:
            out.append([r["grade"], t, t + 0.1])
    return out


def strip(rows, bad, dur):
    x = lambda t: 1000 * t / dur
    out = ['<svg viewBox="0 0 1000 92">']
    out += [f'<rect x="{x(a):.2f}" y="30" width="{max(x(b) - x(a), .5):.2f}" height="34" fill="{COLOR[g]}"/>' for g, a, b in spans(rows)]
    last = -99
    for i, s in enumerate(bad, 1):
        m = max(x((s["start_s"] + s["end_s"]) / 2), last + 21)
        last = m
        out.append(f'<circle cx="{m:.0f}" cy="14" r="9.5" fill="#111b2b"/><text x="{m:.0f}" y="18" text-anchor="middle" font-size="12" fill="#fff">{i}</text>')
    for k in range(0, int(dur // 60) + 1, 5):
        out.append(f'<text x="{min(max(x(k * 60), 16), 984):.0f}" y="84" text-anchor="middle" font-size="14" fill="#526077">{k} 分</text>')
    return "".join(out) + "</svg>"


def error_chart(rows, dur):
    """Horizontal error over time on a log axis, coloured by grade."""
    W, H, L, T = 1000, 330, 62, 12
    lo, hi = math.log10(0.01), math.log10(30)
    x = lambda t: L + (W - L - 6) * t / dur
    y = lambda e: T + (H - T - 34) * (hi - math.log10(max(e, 0.01))) / (hi - lo)
    out = [f'<svg viewBox="0 0 {W} {H}">']
    for v, name in ((0.01, "1 cm"), (0.1, "10 cm"), (1, "1 m"), (10, "10 m")):
        out.append(f'<line x1="{L}" x2="{W - 6}" y1="{y(v):.1f}" y2="{y(v):.1f}" stroke="#dde3eb"/>'
                   f'<text x="{L - 8}" y="{y(v) + 5:.1f}" text-anchor="end" font-size="14" fill="#526077">{name}</text>')
    out.append(f'<line x1="{L}" x2="{W - 6}" y1="{y(.5):.1f}" y2="{y(.5):.1f}" stroke="#111b2b" stroke-dasharray="6 5"/>'
               f'<text x="{L + 8}" y="{y(.5) - 7:.1f}" font-size="14">A の目標 0.5 m</text>')
    for g in "CBA":
        d = "".join(f"M{x(float(r['elapsed_s'])):.1f} {y(float(r['reference_error_m'])):.1f}h.01"
                    for r in rows if r["grade"] == g and r["reference_error_m"])
        out.append(f'<path d="{d}" stroke="{COLOR[g]}" stroke-width="3.4" stroke-linecap="round" fill="none"/>')
    for k in range(0, int(dur // 60) + 1, 5):
        out.append(f'<text x="{x(k * 60):.0f}" y="{H - 8}" text-anchor="middle" font-size="14" fill="#526077">{k} 分</text>')
    return "".join(out) + "</svg>"


CSS = """
@page{size:A4;margin:0}*{box-sizing:border-box;margin:0}
body{font:400 10.2pt/1.65 R,"Noto Sans JP",IPAPGothic,sans-serif;color:#111b2b;font-feature-settings:"palt";-webkit-print-color-adjust:exact}
section{width:210mm;height:297mm;padding:15mm 16mm 12mm;position:relative;page-break-after:always;overflow:hidden}
section:last-child{page-break-after:auto}
b,h1,h2,h3,th,svg text{font-weight:700}h1{font-size:21pt;line-height:1.35}h2{font-size:15pt;margin-bottom:2.5mm}h3{font-size:11.5pt;margin:5mm 0 1.5mm}
.top{display:flex;justify-content:space-between;font-size:8.6pt;color:#526077;border-bottom:1px solid #cfd7e2;padding-bottom:2mm;margin-bottom:6mm}
.lead{font-size:11.2pt;margin:2.5mm 0 4.5mm}
.tiles{display:flex;gap:4mm;margin-bottom:4.5mm}.tile{flex:1;border:1px solid #cfd7e2;border-top:2mm solid;border-radius:1.5mm;padding:2.5mm 3.5mm}
.tile .n{font-size:22pt;font-weight:700;line-height:1.25}.tile .n small{font-size:10pt;font-weight:400;color:#526077;margin-left:2mm}.tile p{font-size:8.8pt;color:#3b485c}
.map{border:1px solid #cfd7e2;border-radius:1.5mm;display:block;width:100%}svg{display:block;width:100%}
.note{font-size:8.2pt;color:#526077;line-height:1.55;margin-top:1.5mm}
table{width:100%;border-collapse:collapse;font-size:9.2pt;margin-top:3mm}th,td{padding:1.45mm 2mm;border-bottom:1px solid #dde3eb;text-align:left;vertical-align:top}
th{font-size:8.4pt;color:#526077;border-color:#111b2b}.num{text-align:right;font-variant-numeric:tabular-nums}
.key i{display:inline-block;width:3.2mm;height:3.2mm;border-radius:.8mm;margin:0 1.2mm 0 4mm;vertical-align:-.3mm}.key{font-size:9pt}
ul{padding-left:5mm}li{margin-bottom:1mm}.foot{position:absolute;left:16mm;right:16mm;bottom:8mm;font-size:7.8pt;color:#526077}
"""


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dir", type=Path, required=True)
    ap.add_argument("--title", required=True)
    ap.add_argument("--sample-note", default="")
    ap.add_argument("--credit", default="")
    ap.add_argument("--other-run", nargs=2, metavar=("NAME", "JSON"),
                    help="diagnosis.json of another scored drive, quoted on page 3")
    ap.add_argument("--font-dir", type=Path)
    a = ap.parse_args()
    d = json.loads((a.dir / "diagnosis.json").read_text())
    rows = list(csv.DictReader(open(a.dir / "track_graded.csv")))
    bad, pct, dur, check = d["bad_stretches"], d["grade_pct"], d["duration_s"], d.get("check")
    esc = html.escape
    font = ""
    if a.font_dir:
        f = a.font_dir.resolve().as_uri()
        font = "".join(f"@font-face{{font-family:R;font-weight:{w};src:url({f}/noto-sans-jp-{s}-{w}-normal.woff2){r}}}"
                       for w in (400, 700) for s, r in (("japanese", ""), ("latin", ";unicode-range:U+0020-007E")))
    head = f'<div class="top"><span><b>走行ログ診断レポート</b>{"（見本）" if a.sample_note else ""}</span><span>{esc(a.title)}</span></div>'
    key = '<div class="key">' + "".join(f'<i style="background:{COLOR[g]}"></i>{g} {NAME[g]}' for g in "ABC") + "</div>"
    foot = lambda n: f'<div class="foot">{esc(a.credit)}<span style="float:right">{n}</span></div>'
    longest = sorted(bad, key=lambda s: -s["duration_s"])[:3]
    share = 100 * sum(s["duration_s"] for s in longest) / (pct["C"] / 100 * dur)
    tiles = "".join(f'<div class="tile" style="border-top-color:{COLOR[g]}"><b>{g}　{NAME[g]}</b><div class="n">{pct[g]:.0f}%'
                    f'<small>{mmss(pct[g] / 100 * dur)}</small></div><p>{USE[g]}</p></div>' for g in "ABC")
    p1 = (f'<section>{head}<h1>この走行で位置の基準に使えるのは、<br>全体の {pct["A"]:.0f}% です</h1>'
          f'<p class="lead">{mmss(dur)} の走行を解き直し、時刻ごとに 3 段階で判定しました。使わないほうがよい時間は合計 {mmss(pct["C"] / 100 * dur)} です。'
          f'その約 {share:.0f}% は、長い 3 区間（{"、".join(str(bad.index(s) + 1) for s in sorted(longest, key=lambda s: s["start_s"]))} 番）に集まっています。</p>'
          f'<div class="tiles">{tiles}</div>{track_map(rows, bad, a.dir / "tiles", 1.22)}'
          f'<p class="note">番号は 2 ページの表に対応します。途切れた線は位置を出せなかった区間です。C の線は、位置そのものがずれている可能性があります。'
          f'割合は四捨五入のため、合計が 100% にならないことがあります。地図: 国土地理院 淡色地図（加工）。{esc(a.sample_note)}</p>{foot(1)}</section>')

    def why(s):
        t = "、".join(CAUSE[c] for c in s["causes"])
        return t + ("（推定）" if s["causes"] != ["unknown"] else "")

    body = "".join(f'<tr><td><b>{i}</b></td><td>{mmss(s["start_s"])}–{mmss(s["end_s"])}</td><td class="num">{s["duration_s"]:.0f} 秒</td>'
                   f'<td class="num">{s["no_solution_pct"]:.0f}%</td><td class="num">{s["tracked_satellites"]:.0f} 機</td>'
                   f'<td class="num">{"–" if s["blocked_share"] is None else format(100 * s["blocked_share"], ".0f") + "%"}</td><td>{why(s)}</td></tr>'
                   for i, s in enumerate(bad, 1))
    blocked = sum(s["duration_s"] for s in bad if "blocked" in s["causes"])
    unknown = [str(i) for i, s in enumerate(bad, 1) if s["causes"] == ["unknown"]]
    p2 = (f'<section>{head}<h2>使わないほうがよい区間は {len(bad)} か所</h2>{key}<div style="margin:3mm 0 1mm">{strip(rows, bad, dur)}</div>'
          f'<table><tr><th></th><th>時刻（分:秒）</th><th class="num">長さ</th><th class="num">位置なし</th><th class="num">受信衛星</th><th class="num">死角の割合</th><th>考えられる原因</th></tr>{body}</table>'
          f'<p class="note">3 秒以上の区間を掲載（ほかに短いものが {d["short_bad_stretches"]} か所）。5 秒以内で隣り合う区間はまとめています。時刻はログの開始からの経過。'
          f'受信衛星は区間の平均で、この走行の普段の値（中央値）は {bad[0]["typical_satellites"] if bad else 0:.0f} 機。死角の割合は、3D 都市モデルで建物や高架に隠れると推定した衛星の割合です。</p>'
          f'<h3>読み取れること</h3><ul><li><b>主な要因は建物と高架だと推定しています。</b>上の区間の合計時間のうち {100 * blocked / max(1, sum(s["duration_s"] for s in bad)):.0f}% で、衛星の 4 割以上が死角に入っていました。</li>'
          + (f'<li><b>{"・".join(unknown)} 番は原因を特定できていません。</b>衛星の数や死角の割合だけでは説明できず、受信信号を個別に調べる必要があります。</li>' if unknown else "")
          + '</ul><h3>おすすめの対応</h3><ul><li><b>このログの使い方:</b> 自己位置推定の評価や地図づくりには A だけを使い、C は評価の対象から外してください。</li>'
          '<li><b>次の走行:</b> C の長い区間は、GNSS だけで埋めるのは難しい場所です。IMU や車速を同時に記録すると、短い途切れから補える可能性があります。</li>'
          '<li><b>経路の見直し:</b> 基準データを取ることが目的なら、長い C の区間を避ける経路が確実です。</li></ul>'
          f'{foot(2)}</section>')
    p3 = f"<section>{head}"
    if check:
        A, B, C = check["A"], check["B"], check["C"]
        over = round(B["epochs"] * (1 - B["within_pct"] / 100))
        usable_c = sum(1 for r in rows if r["grade"] == "C" and r["reference_error_m"] and float(r["reference_error_m"]) <= 0.5)
        fmt = lambda v: f"{v:.2f} m"
        t = "".join(f'<tr><td><i style="display:inline-block;width:3mm;height:3mm;background:{COLOR[g]}"></i> <b>{g} {NAME[g]}</b></td><td class="num">{s["epochs"]:,}</td>'
                    f'<td class="num">{fmt(s["median_m"])}</td><td class="num">{fmt(s["p95_m"])}</td><td class="num">{fmt(s["max_m"])}</td>'
                    f'<td class="num">{(format(math.floor(s["within_pct"] * 10) / 10, ".1f") + "%（" + format(s["limit_m"], "g") + " m 以内）") if "limit_m" in s else "目標なし"}</td></tr>'
                    for g, s in (("A", A), ("B", B), ("C", C)))
        p3 += (f'<h2>答え合わせ: 「信用できる」の判定は当たっていたか</h2><p>この見本では、高精度の基準装置による正解の軌跡があります。判定には使わず、判定を終えたあとの確認だけに使いました。</p>'
               f'<table><tr><th>判定</th><th class="num">点数</th><th class="num">誤差の中央値</th><th class="num">95% 値</th><th class="num">最大</th><th class="num">目標を満たした割合</th></tr>{t}</table>'
               f'<h3>時刻ごとの水平誤差（対数目盛）</h3>{key}{error_chart(rows, dur)}'
               f'<ul style="margin-top:2mm"><li><b>A は {A["epochs"]:,} 点のうち {"すべてが" if A["within_pct"] == 100 else format(math.floor(A["within_pct"] * 10) / 10, ".1f") + "% が"} {A["limit_m"]} m 以内でした</b>（最大 {A["max_m"]:.2f} m）。</li>'
               f'<li><b>B には外れが混じります。</b>{B["epochs"]} 点のうち {over} 点が {B["limit_m"]:g} m を超え、最大は {B["max_m"]:.0f} m でした。基準には使わないでください。</li>'
               f'<li><b>C にも使える点はあります。</b>{C["epochs"]:,} 点のうち {usable_c} 点は 0.5 m 以内でしたが、正解がなければ見分けられないため除外しています。</li>')
        if a.other_run:
            o = json.loads(Path(a.other_run[1]).read_text())["check"]["A"]
            p3 += (f'<li><b>別の走行ではここまで揃いません。</b>同じルールを{esc(a.other_run[0])}に使うと、A の {o["epochs"]:,} 点のうち {o["limit_m"]} m 以内は '
                   f'{math.floor(o["within_pct"] * 10) / 10:.1f}%、最大は {o["max_m"]:.2f} m でした。</li>')
        p3 += '</ul>'
    p3 += ('<h3>方法と限界</h3><ul>'
           '<li><b>入力:</b> 車の受信機と基準局の観測データ、衛星の航法データ。IMU とカメラは使っていません。</li>'
           '<li><b>判定:</b> A = 確定解（FIX）が 2 秒以上続いた時刻。B = 前後 10 秒以内に A がある時刻。C = 残りすべて（位置なしと単独測位を含む）。</li>'
           '<li><b>対象は水平位置です。</b>高さ、向き、速度は判定していません。</li>'
           '<li><b>原因は推定です。</b>死角は 2023 年の 3D 都市モデルから計算しており、走行した当時の街並みや、樹木、周りの車は含みません。</li>'
           '<li><b>安全性を保証するものではありません。</b>別の場所や受信機で、同じ的中率になるとは限りません。</li></ul>'
           f'<p class="note">{esc(a.sample_note)}　解析: libgnss++（オープンソース）。正解がないログでは、このページの答え合わせは付きません。</p>{foot(3)}</section>')
    (a.dir / "report.html").write_text(f'<!doctype html><html lang="ja"><meta charset="utf-8"><title>走行ログ診断レポート</title><style>{font}{CSS}</style>{p1}{p2}{p3}</html>')


if __name__ == "__main__":
    main()
