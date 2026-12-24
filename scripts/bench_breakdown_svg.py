"""Stacked bars of the mean wall time per 20 Hz control step (from bench log.csv files) -> SVG.

  .venv/bin/python scripts/bench_breakdown_svg.py outputs/bench/breakdown.svg \
      "label=outputs/bench_final/cad_backhoe_cam0" \
      "label=outputs/bench_final/cad_backhoe_cam1_360p" ...

SVG text is left to the viewer's fonts (Japanese labels allowed). Display of measured data only.
"""
import csv
import sys
from pathlib import Path

import numpy as np

COLORS = {"physics": "#4a78c2", "machine": "#4a78c2", "terrain": "#e08a2c", "support": "#3c8d40",
          "grains": "#b33", "vis": "#8a63c2", "render": "#8c5a46", "other": "#d08ab0"}
NAMES = {"physics": "物理(Genesis)", "machine": "機械モデル", "terrain": "地形T0", "support": "車輪支持",
         "grains": "剛体粒", "vis": "表示メッシュ更新", "render": "カメラ描画", "other": "その他"}


def breakdown(run: Path) -> dict[str, float]:
    with open(run / "log.csv") as f:
        rows = list(csv.DictReader(f))[1:]
    keys = [k for k in rows[0] if k.endswith("_s") and k not in ("wall_step_s", "sim_s")]
    # rocks_s: the pool column of logs written before contract 0.4.0 (now grains_s)
    out = {("grains" if k == "rocks_s" else k[:-2]): 1e3 * float(np.mean([float(r[k]) for r in rows]))
           for k in keys}
    wall = 1e3 * float(np.mean([float(r["wall_step_s"]) for r in rows]))
    out["other"] = max(wall - sum(out.values()), 0.0)
    return {k: v for k, v in out.items() if v > 0.05}


def main() -> None:
    dst = Path(sys.argv[1])
    items = [a.split("=", 1) for a in sys.argv[2:]]
    data = [(lab, breakdown(Path(p))) for lab, p in items]
    W, row, left, scale = 900, 34, 250, 9.0  # px per ms
    H = 90 + row * len(data) + 70
    font = "'Noto Sans CJK JP','Hiragino Sans','Yu Gothic',sans-serif"
    s = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" '
         + f'font-family="{font}" font-size="13">',
         f'<rect width="{W}" height="{H}" fill="#fff"/>',
         f'<text x="{W / 2}" y="26" text-anchor="middle" font-size="17" font-weight="bold">'
         + '制御1ステップ（50 ms）あたりの平均処理時間と内訳</text>']
    y0 = 50
    for k, (lab, b) in enumerate(data):
        y = y0 + k * row
        s.append(f'<text x="{left - 8}" y="{y + 20}" text-anchor="end">{lab}</text>')
        x = left
        for key, v in b.items():
            w = v * scale
            s.append(f'<rect x="{x:.1f}" y="{y + 5}" width="{w:.1f}" height="{row - 10}" '
                     f'fill="{COLORS.get(key, "#999")}"><title>{NAMES.get(key, key)} '
                     f'{v:.1f} ms</title></rect>')
            x += w
        s.append(f'<text x="{x + 6:.1f}" y="{y + 20}" font-size="12">'
                 f'{sum(b.values()):.0f} ms</text>')
    yb = y0 + row * len(data)
    xb = left + 50 * scale
    s.append(f'<line x1="{xb}" y1="{y0 - 4}" x2="{xb}" y2="{yb + 4}" stroke="#d22" '
             'stroke-width="2" stroke-dasharray="6 4"/>')
    s.append(f'<text x="{xb + 4}" y="{y0 - 8}" fill="#d22" font-size="12">'
             '実時間の予算 50 ms</text>')
    for t in range(0, 71, 10):
        xt = left + t * scale
        s.append(f'<line x1="{xt}" y1="{yb + 4}" x2="{xt}" y2="{yb + 10}" stroke="#666"/>'
                 f'<text x="{xt}" y="{yb + 24}" text-anchor="middle" font-size="11">{t}</text>')
    s.append(f'<text x="{left + 35 * scale}" y="{yb + 42}" text-anchor="middle" '
             'font-size="12">ms / 制御ステップ</text>')
    used = [k for k in COLORS if any(k in b for _, b in data)]
    seen, lx = set(), 20
    for key in used:
        name = NAMES[key]
        if name in seen:
            continue
        seen.add(name)
        s.append(f'<rect x="{lx}" y="{H - 22}" width="14" height="14" fill="{COLORS[key]}"/>'
                 f'<text x="{lx + 18}" y="{H - 10}" font-size="12">{name}</text>')
        lx += 30 + 13 * len(name)
    s.append("</svg>")
    dst.write_text("\n".join(s))
    print(dst)


if __name__ == "__main__":
    main()
