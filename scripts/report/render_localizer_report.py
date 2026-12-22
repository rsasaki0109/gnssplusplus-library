#!/usr/bin/env python3
"""Render score_localizer.py output as a three-page Japanese report (HTML).

    render_localizer_report.py --score base.json [--after recovered.json] \\
        --dir report --osm osm.json --title "..." [--font-dir ...]
    node scripts/report/print_pdf.mjs report/localizer_report.html out.pdf

Pages: 1 what is off and what to fix first, 2 every deviation with the evidence
for the worst software one, 3 check against the reference and limits.
The recommended fix on page 1 and 2 is the one of example_localizer.py
(--recover-after); write that part anew for another localizer.
"""

import argparse
import html
import json
import math
from pathlib import Path

from render_log_report import CSS, ZOOM, basemap, mmss, world

COLOR = {"within": "#1f6fd6", "software": "#d03b3b", "gnss": "#d99400", "unclear": "#7a4fc4", "none": "#9aa5b5"}
CAUSE = {"software": "ソフト側", "gnss": "GNSS 側", "unclear": "切り分けできず"}


def fmap(series, devs, osm, aspect):
    def kind(r):
        if r.get("verdict") == "off":
            return next((d["cause"] for d in devs if d["start_s"] - .01 <= r["t"] <= d["end_s"] + .01), "none")
        return "within" if r.get("verdict") == "within" else "none"

    pts = [(*world(r["lat"], r["lon"]), kind(r), r["t"]) for r in series]
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    w = max(max(xs) - min(xs), (max(ys) - min(ys)) * aspect) * 1.12
    h = w / aspect
    x0, y0, u = (min(xs) + max(xs) - w) / 2, (min(ys) + max(ys) - h) / 2, w / 1000
    H = 1000 / aspect
    out = [f'<svg viewBox="0 0 1000 {H:.0f}" class="map"><image href="data:image/jpeg;base64,{basemap(osm, (x0, y0, x0 + w, y0 + h))}" '
           f'width="1000" height="{H:.0f}" preserveAspectRatio="none"/>']
    for g, width in (("none", 4), ("within", 5), ("gnss", 8), ("unclear", 8), ("software", 8)):
        lines, last = [], None
        for x, y, k, t in pts:
            if k == g:
                if last is None or t - last > .5:
                    lines.append([])
                lines[-1].append(f"{(x - x0) / u:.1f},{(y - y0) / u:.1f}")
                last = t
        d = "".join(f'<polyline points="{" ".join(p if len(p) > 1 else p * 2)}"/>' for p in lines)
        out.append(f'<g fill="none" stroke-linecap="round" stroke-linejoin="round"><g stroke="#fff" stroke-width="{width + 3}">{d}</g>'
                   f'<g stroke="{COLOR[g]}" stroke-width="{width}">{d}</g></g>')
    placed = []
    for i, d in enumerate(devs, 1):
        wx, wy = world(d["lat"], d["lon"])
        px, py = (wx - x0) / u, (wy - y0) / u
        options = [(px + r * math.cos(a * math.pi / 6), py + r * math.sin(a * math.pi / 6))
                   for r in (36, 54, 76, 100, 130) for a in (9, 3, 0, 6, 10, 8, 2, 4, 11, 7, 1, 5)]
        q = next((q for q in options if 20 < q[0] < 980 and 20 < q[1] < H - 20 and all(math.dist(q, k) > 38 for k in placed)), options[0])
        placed.append(q)
        out.append(f'<line x1="{px:.0f}" y1="{py:.0f}" x2="{q[0]:.0f}" y2="{q[1]:.0f}" stroke="#111b2b" stroke-width="2"/>'
                   f'<circle cx="{q[0]:.0f}" cy="{q[1]:.0f}" r="17" fill="{COLOR[d["cause"]]}" stroke="#fff" stroke-width="2.5"/>'
                   f'<text x="{q[0]:.0f}" y="{q[1] + 6.5:.0f}" text-anchor="middle" font-size="18" fill="#fff">{i}</text>')
    bar = 200 / (40075016.7 * math.cos(math.radians(series[0]["lat"])) / (256 * 2 ** ZOOM)) / u
    y = H - 26
    out.append(f'<rect x="18" y="{y - 26:.0f}" width="{bar + 28:.0f}" height="40" fill="#fff" opacity=".9" rx="5"/><path d="M32 {y - 6:.0f}v8h{bar:.0f}v-8" fill="none" stroke="#111b2b" stroke-width="2.5"/>'
               f'<text x="{32 + bar / 2:.0f}" y="{y - 6:.0f}" text-anchor="middle" font-size="17">200 m</text></svg>')
    return "".join(out)


def evidence(series, dev):
    """Localizer and GNSS input error around one deviation, both against our track."""
    a, b = dev["start_s"] - 15, dev["end_s"] + 10
    rows = [r for r in series if a <= r["t"] <= b and r["err"] is not None]
    top = math.ceil(max(max(r["err"], min(r["input_err"] or 0, r["err"] + 1)) for r in rows)) + .3
    W, H, L, T = 1000, 250, 58, 12
    x = lambda t: L + (W - L - 180) * (t - a) / (b - a)
    y = lambda e: T + (H - T - 32) * (1 - min(e, top) / top)
    out = [f'<svg viewBox="0 0 {W} {H}"><rect x="{x(dev["start_s"]):.1f}" y="{T}" width="{x(dev["end_s"]) - x(dev["start_s"]):.1f}" height="{H - T - 32}" fill="#fbeaea"/>']
    for v in range(int(top) + 1):
        out.append(f'<line x1="{L}" x2="{W - 180}" y1="{y(v):.1f}" y2="{y(v):.1f}" stroke="#dde3eb"/><text x="{L - 8}" y="{y(v) + 5:.1f}" text-anchor="end" font-size="14" fill="#526077">{v} m</text>')
    for key, col, name in (("err", COLOR["software"], "ソフトの出力"), ("input_err", COLOR["within"], "GNSS の入力")):
        d, last = "", None
        for r in rows:
            if r[key] is None:
                continue
            d += f'{"L" if last is not None and r["t"] - last <= .5 else "M"}{x(r["t"]):.1f} {y(r[key]):.1f}'
            last, end = r["t"], r[key]
        out.append(f'<path d="{d}" fill="none" stroke="{col}" stroke-width="2.6" stroke-linejoin="round"/>')
    for i, (col, name) in enumerate(((COLOR["software"], "ソフトの出力"), (COLOR["within"], "GNSS の入力"))):
        out.append(f'<path d="M{W - 160} {T + 24 + 30 * i}h26" stroke="{col}" stroke-width="4"/><text x="{W - 126}" y="{T + 29 + 30 * i}" font-size="15">{name}</text>')
    for t in range(int(a // 15 + 1) * 15, int(b) + 1, 15):
        out.append(f'<text x="{x(t):.0f}" y="{H - 8}" text-anchor="middle" font-size="14" fill="#526077">{mmss(t)}</text>')
    return "".join(out) + "</svg>"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--score", type=Path, required=True)
    ap.add_argument("--after", type=Path)
    ap.add_argument("--dir", type=Path, required=True)
    ap.add_argument("--osm", type=Path, required=True, help="map data from osm_map.py")
    ap.add_argument("--title", required=True)
    ap.add_argument("--sample-note", default="")
    ap.add_argument("--credit", default="")
    ap.add_argument("--font-dir", type=Path)
    a = ap.parse_args()
    a.dir.mkdir(parents=True, exist_ok=True)
    d = json.loads(a.score.read_text())
    after = json.loads(a.after.read_text()) if a.after else None
    series, devs, n, check = d["series"], d["deviations"], d["counts"], d.get("check")
    step = d["interval_s"]
    esc = html.escape
    by = {c: [x for x in devs if x["cause"] == c] for c in CAUSE}
    # Standing still off by a metre is one error, however long the red light:
    # totals count driving only.
    secs = {c: sum(x["moving_s"] for x in v) for c, v in by.items()}
    metres = {c: sum(x["distance_m"] for x in v) for c, v in by.items()}
    off = lambda s: sum(x["moving_s"] for x in s["deviations"])
    big = max(devs, key=lambda x: x["max_m"])
    long_sw = [x for x in by["software"] if x["duration_s"] >= 10]
    num = lambda v: "・".join(str(devs.index(x) + 1) for x in v)
    font = ""
    if a.font_dir:
        f = a.font_dir.resolve().as_uri()
        font = "".join(f"@font-face{{font-family:R;font-weight:{w};src:url({f}/noto-sans-jp-{s}-{w}-normal.woff2){r}}}"
                       for w in (400, 700) for s, r in (("japanese", ""), ("latin", ";unicode-range:U+0020-007E")))
    css = CSS + ".do{background:#111b2b;color:#fff;border-radius:1.5mm;padding:3.5mm 5mm;margin-bottom:4.5mm}.do b{font-size:12pt}.do p{font-size:9.6pt;color:#d5deeb;margin-top:.8mm}.do .m{color:#fff}.dense td,.dense th{padding:1mm 2mm;font-size:8.8pt}"
    head = f'<div class="top"><span><b>位置ズレ原因診断レポート</b>{"（見本）" if a.sample_note else ""}</span><span>{esc(a.title)}</span></div>'
    foot = lambda k: f'<div class="foot">{esc(a.credit)}<span style="float:right">{k}</span></div>'
    keys = (("within", "1 m 以内"), ("software", "ズレ: ソフト側"), ("gnss", "ズレ: GNSS 側"), ("unclear", "ズレ: 切り分けできず"), ("none", "判定できない・境界"))
    key = '<div class="key" style="margin-bottom:1.5mm">' + "".join(f'<i style="background:{COLOR[c]}"></i>{t}' for c, t in keys) + "</div>"
    dt = (f'同じログで試すと、走行中のズレは計 {off(d):.0f} 秒から {off(after):.0f} 秒に減り、ソフト側と判定されるズレは{"なくなりました" if not any(x["cause"] == "software" for x in after["deviations"]) else "減りました"}。' if after else "")
    tile = lambda c, text: (f'<div class="tile" style="border-top-color:{COLOR[c]}"><b>{CAUSE[c]}</b><div class="n">{len(by[c])} か所<small>計 {metres[c]:.0f} m</small></div><p>{text}</p></div>')
    p1 = (f'<section>{head}<h1>1 m を超えるズレが {len(devs)} か所。<br>うち {len(by["software"])} か所は、ソフト側が原因です</h1>'
          f'<p class="lead">御社の位置推定の出力を、同じログから計算し直した軌跡と比べました。{mmss(n["epochs"] * step)} の走行のうち、判定できたのは {100 * n["judged"] / n["epochs"]:.0f}% です。最大のズレは {devs.index(big) + 1} 番の {big["max_m"]:.1f} m でした（{CAUSE[big["cause"]]}）。</p>'
          f'<div class="do"><b>すぐ直せるところ: GNSS が回復しても、ずれたまま戻らない</b><p>{num(long_sw)} 番では、正しい GNSS が届いているのに、停車をはさんで 1 分近く、出力がずれたままでした。'
          f'GNSS を外れ値として捨て続けているときの典型的な動きです。2 秒続けて捨てたら GNSS の位置に戻す処理を入れてください。{dt}</p></div>'
          f'<div class="tiles">{tile("software", "GNSS は正しいのに出力がずれた。直せる")}{tile("gnss", "GNSS が途切れたか、ずれていた")}{tile("unclear", "どちらとも言えない")}</div>'
          f'{key}{fmap(series, devs, (a.osm, a.font_dir and a.font_dir / "noto-sans-jp-japanese-500-normal.woff"), 1.55)}<p class="note">番号は 2 ページの表に対応します。計は、ずれたまま走った距離です。地図: © OpenStreetMap contributors（openstreetmap.org/copyright）。{esc(a.sample_note)}</p>{foot(1)}</section>')

    def state(x):
        if x["input_median_m"] is None:
            return "すべて途切れ"
        if x["input_missing_pct"] >= 50:
            return f'{x["input_missing_pct"]:.0f}% 途切れ、出てもずれ {x["input_median_m"]:.1f} m'
        return f'ずれの中央値 {x["input_median_m"]:.1f} m' + (f'、{x["input_missing_pct"]:.0f}% 途切れ' if x["input_missing_pct"] >= 5 else "")

    body = "".join(f'<tr><td><b>{i}</b></td><td>{mmss(x["start_s"])}–{mmss(x["end_s"])}</td><td class="num">{x["duration_s"]:.0f} 秒</td><td class="num">{x["distance_m"]:.0f} m</td><td class="num">{x["max_m"]:.1f} m</td>'
                   f'<td>{state(x)}</td><td><i style="display:inline-block;width:3mm;height:3mm;background:{COLOR[x["cause"]]}"></i> {CAUSE[x["cause"]]}</td></tr>' for i, x in enumerate(devs, 1))
    worst = max(by["software"], key=lambda x: x["max_m"] * x["duration_s"])
    p2 = (f'<section>{head}<h2>ズレの一覧と原因</h2><table class="dense" style="margin-top:0"><tr><th></th><th>時刻（分:秒）</th><th class="num">長さ</th><th class="num">走った距離</th><th class="num">最大のズレ</th><th>そのときの GNSS の入力</th><th>原因</th></tr>{body}</table>'
          f'<p class="note">1 秒以上続いたものを掲載。3 秒以内で隣り合うものはまとめています。時刻はログの開始からの経過。長さには停車中も含みます。</p>'
          f'<h3>ソフト側と判断した証拠（{devs.index(worst) + 1} 番）</h3>{evidence(series, worst)}'
          f'<p class="note">計算し直した軌跡との距離。背景が赤い時間がズレの区間です。GNSS の入力（青）が正しい位置に戻ったあとも、ソフトの出力（赤）は離れたままです。</p><h3>直す順番</h3><ul>'
          f'<li><b>1. 回復処理を入れる（{num(long_sw)} 番）。</b>GNSS を捨て続けたときに位置を取り直す処理です。{f"今回のログで試すと、停車中を含めて {sum(x["duration_s"] for x in devs):.0f} 秒から {sum(x["duration_s"] for x in after["deviations"]):.0f} 秒に、走行中だけでは {off(d):.0f} 秒から {off(after):.0f} 秒に減りました。" if after else ""}</li>'
          f'<li><b>2. GNSS の信頼度を見直す（{num(by["gnss"])} 番）。</b>最大 {big["max_m"]:.1f} m のズレを含み、走った距離ではこちらのほうが長いです。途切れる直前のずれた値を取り込んでいないかを確かめてください。設定だけでは直らない可能性があります。</li>'
          + (f'<li><b>3. {num(by["unclear"])} 番は後回しで構いません。</b>短く、原因も絞れていません。</li>' if by["unclear"] else "") + f'</ul>{foot(2)}</section>')
    p3 = f"<section>{head}"
    if check:
        dec = [x for x in devs if x["cause"] != "unclear"]
        same = sum(x["cause"] == x["check"]["cause"] for x in dec)
        pc = lambda p, q: f"{math.floor(1000 * p / q) / 10:.1f}%"
        p3 += ('<h2>答え合わせ: この診断は当たっていたか</h2><p>この見本では、高精度の基準装置による正解の軌跡があります。診断には使わず、終わったあとの確認だけに使いました。</p>'
               '<table><tr><th>診断</th><th class="num">件数</th><th class="num">正解と一致</th><th class="num">割合</th></tr>'
               f'<tr><td><b>「1 m を超えてずれている」</b></td><td class="num">{check["off"]:,} 点</td><td class="num">{check["off_true"]:,} 点</td><td class="num">{pc(check["off_true"], check["off"])}</td></tr>'
               f'<tr><td><b>「1 m 以内に収まっている」</b></td><td class="num">{check["within"]:,} 点</td><td class="num">{check["within_true"]:,} 点</td><td class="num">{pc(check["within_true"], check["within"])}</td></tr>'
               f'<tr><td><b>ズレの原因</b>（切り分けできた区間）</td><td class="num">{len(dec)} か所</td><td class="num">{same} か所</td><td class="num">{pc(same, len(dec))}</td></tr></table>'
               '<h3>見逃しもあります</h3><ul>'
               f'<li><b>実際のズレのうち、指摘できたのは {100 * check["off_true"] / check["all_true_off"]:.0f}% です。</b>1 m を超えてずれていた {check["all_true_off"]:,} 点のうち {check["off_true"]:,} 点です。残りの多くは「判定できない」時間にありました。</li>'
               '<li><b>指摘がない場所が正しいとは限りません。</b>地図の灰色の部分は、合っているともずれているとも言えません。</li>')
        if after:
            q = after["check"]
            p3 += (f'<li><b>直した効果も、走行全体では小さくなります。</b>正解と比べると、停車中を含めて 1 m を超えるズレは {check["all_true_off"]:,} 点から {q["all_true_off"]:,} 点（{100 * (1 - q["all_true_off"] / check["all_true_off"]):.0f}% 減）でした。'
                   f'判定できない時間では、逆に {check["unjudged_true_off"]:,} 点から {q["unjudged_true_off"]:,} 点に増えています。</li>')
        b = check.get("bridge")
        p3 += '</ul><h3>診断のしかた</h3><ul>'
        p3 += (f'<li><b>1. 位置を計算し直す。</b>御社の受信機と基準局のログを解き直し、信用できる時刻だけを選びます（走行時間の {100 * (n["judged"] - n["judged_bridged"]) / n["epochs"]:.0f}%）。</li>'
               f'<li><b>2. 途切れをつなぐ。</b>前後の信用できる位置を、車速とジャイロでつなぎます。不確かさが 1 m 以内と計算できた時刻だけを使います（{100 * n["judged_bridged"] / n["epochs"]:.0f}%）。</li>'
               '<li><b>3. 比べる。</b>不確かさを差し引いても 1 m を超えて離れていれば「ズレ」とします。</li>'
               '<li><b>4. 原因を分ける。</b>そのとき GNSS の入力が正しければソフト側、途切れたかずれていれば GNSS 側とします。</li></ul><h3>限界</h3><ul>')
        if b:
            p3 += f'<li><b>つないだ区間の不確かさは、甘めに出ています。</b>95% が収まるはずの範囲に、実際に収まったのは {b["inside_radius_pct"]:.0f}% でした（誤差の中央値 {b["median_m"]:.2f} m、最大 {b["max_m"]:.2f} m）。</li>'
        p3 += ('<li><b>1 m 以下のズレと、高さや向きは対象外です。</b></li>'
               '<li><b>必要なデータ:</b> 位置推定の出力、受信機の観測データ（RINEX など）、車速、ジャイロ。基準局のデータも使います。</li>'
               '<li><b>安全性を保証するものではありません。</b>場所や機材が変われば、的中率も変わります。</li></ul>')
    p3 += f'<p class="note">{esc(a.sample_note)}</p>{foot(3)}</section>'
    (a.dir / "localizer_report.html").write_text(f'<!doctype html><html lang="ja"><meta charset="utf-8"><title>位置ズレ原因診断レポート</title><style>{font}{css}</style>{p1}{p2}{p3}</html>')


if __name__ == "__main__":
    main()
