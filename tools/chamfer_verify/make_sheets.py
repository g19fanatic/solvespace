#!/usr/bin/env python3
"""Build 6-panel labeled VLM verification contact sheets and a master overview grid."""

import json
import math
import os
import sys
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont

PANEL_W = 600
PANEL_H = 600
BANNER_H = 64
PAD = 6

PANEL_SPECS = [
    ("iso_a.png",     "1. Iso Overview (Front-Right-Top)"),
    ("iso_b.png",     "2. Iso Overview (Back-Left-Bottom)"),
    ("closeup_a.png", "3. Corner Close-Up A"),
    ("closeup_b.png", "4. Corner Close-Up B (Rotated)"),
    ("diag_norm.png", "5. Normals (Grn=OK Yel=FlipHack Red=Back Mag=Face0)"),
    ("diag_wire.png", "6. Wireframe + Defects (Red=Naked/Inter Orn=Origin)"),
]


def load_font(size: int):
    for p in (
        "/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Bold.ttf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
        "/usr/share/fonts/truetype/liberation/LiberationMono-Bold.ttf",
    ):
        if os.path.exists(p):
            try:
                return ImageFont.truetype(p, size)
            except Exception:
                pass
    return ImageFont.load_default()


def status_color(sc: dict):
    if sc.get("boolean_failed") or sc.get("naked_edges", 0) > 0 or sc.get("self_inter", 0) > 0 or sc.get("backfacing", 0) > 0 or sc.get("tris", 0) == 0:
        return (180, 35, 35), "FAIL"
    if (
        sc.get("flip_hack", 0) > 0
        or sc.get("unassigned_face", 0) > 0
        or sc.get("origin_lines", 0) > 0
        or sc.get("hidden_tris", 0) > 0
        or sc.get("corner_tri_hack", 0) > 0
        or sc.get("straight_fillet_cap", 0) > 0
    ):
        return (195, 130, 15), "WARN"
    return (30, 135, 65), "PASS"


def make_sheet(sc: dict, raw_dir: Path, out_dir: Path):
    name = sc["name"]
    sc_dir = raw_dir / name
    font_title = load_font(19)
    font_sub = load_font(14)
    font_lbl = load_font(14)

    W = PANEL_W * 3 + PAD * 4
    H = BANNER_H + PANEL_H * 2 + PAD * 3
    sheet = Image.new("RGB", (W, H), (24, 26, 30))
    draw = ImageDraw.Draw(sheet)

    bg, tag = status_color(sc)
    draw.rectangle([0, 0, W, BANNER_H], fill=bg)
    title = f"[{tag}] {name}  —  {sc.get('desc', '')}"
    metrics = (
        f"tris={sc.get('tris',0)}  boolFail={int(bool(sc.get('boolean_failed')))}  "
        f"naked={sc.get('naked_edges',0)}  inter={sc.get('self_inter',0)}  "
        f"back={sc.get('backfacing',0)}  flipHack={sc.get('flip_hack',0)}  "
        f"hidden={sc.get('hidden_tris',0)}  face0={sc.get('unassigned_face',0)}  "
        f"origLine={sc.get('origin_lines',0)}  vol={sc.get('volume',0.0):.1f}  "
        f"stl={int(bool(sc.get('stl_ok')))}  step={int(bool(sc.get('step_ok')))}"
    )
    draw.text((14, 8), title, fill=(255, 255, 255), font=font_title)
    draw.text((14, 36), metrics, fill=(240, 244, 248), font=font_sub)

    for idx, (fname, label) in enumerate(PANEL_SPECS):
        col = idx % 3
        row = idx // 3
        x0 = PAD + col * (PANEL_W + PAD)
        y0 = BANNER_H + PAD + row * (PANEL_H + PAD)
        fpath = sc_dir / fname
        if fpath.exists():
            im = Image.open(fpath).convert("RGB")
            if im.size != (PANEL_W, PANEL_H):
                im = im.resize((PANEL_W, PANEL_H), Image.Resampling.LANCZOS)
            sheet.paste(im, (x0, y0))
        else:
            draw.rectangle([x0, y0, x0 + PANEL_W, y0 + PANEL_H], fill=(45, 45, 50))
            draw.text((x0 + 20, y0 + 280), f"Missing: {fname}", fill=(220, 80, 80), font=font_title)

        # Label pill
        draw.rectangle([x0, y0, x0 + PANEL_W, y0 + 26], fill=(18, 20, 24))
        draw.text((x0 + 8, y0 + 5), label, fill=(235, 240, 245), font=font_lbl)

    out_path = out_dir / f"{name}_sheet.png"
    sheet.save(out_path)
    return out_path


def make_overview(scenarios: list, raw_dir: Path, out_dir: Path):
    if not scenarios:
        return
    tile = 360
    hdr = 34
    cols = min(5, max(1, math.ceil(math.sqrt(len(scenarios)))))
    rows = math.ceil(len(scenarios) / cols)
    W = cols * (tile + PAD) + PAD
    H = rows * (tile + hdr + PAD) + PAD + 48
    grid = Image.new("RGB", (W, H), (20, 22, 26))
    draw = ImageDraw.Draw(grid)
    font_h = load_font(20)
    font_s = load_font(13)

    n_pass = sum(1 for s in scenarios if status_color(s)[1] == "PASS")
    n_warn = sum(1 for s in scenarios if status_color(s)[1] == "WARN")
    n_fail = sum(1 for s in scenarios if status_color(s)[1] == "FAIL")
    draw.text(
        (14, 12),
        f"Chamfer/Fillet Visual Matrix — {len(scenarios)} scenarios: {n_pass} PASS, {n_warn} WARN, {n_fail} FAIL",
        fill=(245, 248, 250),
        font=font_h,
    )

    for i, sc in enumerate(scenarios):
        c = i % cols
        r = i // cols
        x0 = PAD + c * (tile + PAD)
        y0 = 48 + PAD + r * (tile + hdr + PAD)
        bg, tag = status_color(sc)
        draw.rectangle([x0, y0, x0 + tile, y0 + hdr], fill=bg)
        short = f"[{tag}] {sc['name']}"
        sub = f"nk={sc.get('naked_edges',0)} in={sc.get('self_inter',0)} bk={sc.get('backfacing',0)} fh={sc.get('flip_hack',0)}"
        draw.text((x0 + 6, y0 + 2), short[:38], fill=(255, 255, 255), font=font_s)
        draw.text((x0 + 6, y0 + 18), sub, fill=(235, 240, 245), font=font_s)

        cp = raw_dir / sc["name"] / "closeup_a.png"
        if not cp.exists():
            cp = raw_dir / sc["name"] / "iso_a.png"
        if cp.exists():
            im = Image.open(cp).convert("RGB").resize((tile, tile), Image.Resampling.LANCZOS)
            grid.paste(im, (x0, y0 + hdr))
        draw.rectangle([x0, y0, x0 + tile, y0 + hdr + tile], outline=bg, width=2)

    out_path = out_dir / "overview_grid.png"
    grid.save(out_path)
    return out_path


def main():
    if len(sys.argv) < 3:
        print("Usage: make_sheets.py <raw_dir> <out_dir>")
        sys.exit(2)
    raw_dir = Path(sys.argv[1])
    out_dir = Path(sys.argv[2])
    out_dir.mkdir(parents=True, exist_ok=True)
    score_path = raw_dir / "score.json"
    with open(score_path, "r") as f:
        data = json.load(f)
    scenarios = data.get("scenarios", [])
    for sc in scenarios:
        make_sheet(sc, raw_dir, out_dir)
    make_overview(scenarios, raw_dir, out_dir)
    print(f"Generated {len(scenarios)} contact sheets + overview_grid.png in {out_dir}")


if __name__ == "__main__":
    main()
