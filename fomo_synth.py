"""
[已弃用 DEPRECATED · 2026-08-19] 合成图训/验反馈差,已改为纯实车训练(见 fomo_train.py)。
本脚本不再参与 fomo_train.py 数据管线,仅留作历史参考;请勿再用其产物训练/校准。

fomo_synth.py  —  FOMO 全帧合成数据(带 8×8 网格标签)。
与分类的"紧裁剪"不同:这里造的是整帧 128×128 场景,随机贴 0–N 个锥桶(和偶尔的"其他/人"),
记录中心 → 8×8 网格标签(0=bg 1=cone 2=other)。复用 ../tools/synth_dataset 的抠图/色相/抖动。
每个样本存 data/{train,val}/f_XXXX.png + f_XXXX.npy(8×8 int8 网格)。
用法(TC4D7,在 fomo/ 下): python fomo_synth.py
"""
import sys, random
from pathlib import Path
import numpy as np
from PIL import Image, ImageEnhance

ROOT = Path(__file__).parents[1]                       # PPU_cone/
sys.path.insert(0, str(ROOT / "tools"))
import hsv_cone
import synth_dataset as sd                              # cone_cutout / hue_shift / jitter / load

IMG = 128
GRID = 8
CELL = IMG // GRID                                      # 16
SEED_CONE = ROOT / "work" / "seed" / "orange_cone"
SEED_OTHER = ROOT / "work" / "seed" / "other"
BG_SCENES = ROOT / "work" / "backgrounds"
OUT = Path(__file__).parent / "data"
N_TOTAL = 2000
VAL_FRAC = 0.15
random.seed(1); np.random.seed(1)


def load_bg():
    p = random.choice(SCENES)
    s = sd.load(p)
    W, H = s.size
    side = random.randint(min(W, H) // 2, min(W, H))
    x = random.randint(0, W - side); y = random.randint(0, H - side)
    return s.crop((x, y, x + side, y + side)).resize((IMG, IMG), Image.BILINEAR).convert("RGBA")


def paste_cone(canvas, grid, cutout):
    rgb = sd.hue_shift(cutout.convert("RGB"), random.randint(-6, 18))     # red→orange 覆盖
    cut = Image.merge("RGBA", (*rgb.split(), cutout.split()[3]))
    cut = cut.rotate(random.uniform(-20, 20), expand=True, resample=Image.BILINEAR)
    h = random.randint(22, 78)                                            # 全帧中锥桶像素高
    scale = h / cut.size[1]
    cut = cut.resize((max(6, int(cut.size[0]*scale)), max(6, int(cut.size[1]*scale))), Image.BILINEAR)
    if random.random() < 0.5:
        cut = cut.transpose(Image.FLIP_LEFT_RIGHT)
    cw, ch = cut.size
    px = random.randint(0, IMG - cw) if cw < IMG else 0
    py = random.randint(0, IMG - ch) if ch < IMG else 0
    canvas.alpha_composite(cut, (px, py))
    cx, cy = px + cw // 2, py + ch // 2                                    # 锥桶中心
    if 0 <= cx < IMG and 0 <= cy < IMG:
        grid[cy // CELL, cx // CELL] = 1                                   # cone


def paste_other(canvas, grid, crop):
    c = crop.convert("RGB")
    h = random.randint(30, 90); scale = h / c.size[1]
    c = c.resize((max(6, int(c.size[0]*scale)), max(6, int(c.size[1]*scale))), Image.BILINEAR)
    cw, ch = c.size
    px = random.randint(0, IMG - cw) if cw < IMG else 0
    py = random.randint(0, IMG - ch) if ch < IMG else 0
    canvas.paste(c, (px, py))
    cx, cy = px + cw // 2, py + ch // 2
    if grid[cy // CELL, cx // CELL] == 0:                                  # 不覆盖 cone
        grid[cy // CELL, cx // CELL] = 2                                   # other


def main():
    global SCENES
    SCENES = sd.list_imgs(BG_SCENES)
    cone_crops = sd.list_imgs(SEED_CONE)
    other_crops = sd.list_imgs(SEED_OTHER)
    cutouts = [c for c in (sd.cone_cutout(sd.load(p)) for p in cone_crops) if c is not None]
    print(f"scenes={len(SCENES)} cutouts={len(cutouts)} other={len(other_crops)}")
    if not SCENES or not cutouts:
        print("[!] 缺场景或锥桶抠图,先跑 propose+分拣"); return

    for d in (OUT/"train", OUT/"val"):
        d.mkdir(parents=True, exist_ok=True)
    nval = int(N_TOTAL * VAL_FRAC)
    for i in range(N_TOTAL):
        canvas = load_bg()
        grid = np.zeros((GRID, GRID), np.int8)
        for _ in range(random.randint(0, 4)):                             # 0–4 个锥桶
            paste_cone(canvas, grid, random.choice(cutouts).copy())
        if other_crops and random.random() < 0.3:                         # 偶尔一个"其他/人"
            paste_other(canvas, grid, sd.load(random.choice(other_crops)))
        img = sd.jitter(canvas.convert("RGB"))
        dst = (OUT/"val") if i < nval else (OUT/"train")
        img.save(dst / f"f_{i:05d}.png")
        np.save(dst / f"f_{i:05d}.npy", grid)
    print(f"生成 {N_TOTAL}(val {nval}) -> {OUT}")


if __name__ == "__main__":
    main()
