"""
fomo_train.py  —  训练 TinyFOMO(8×8×4 网格)。**纯实车数据**(已弃用合成图)。
迁移+冻结:加载 cls_backbone.pth 到骨干、冻结 → stage1 只训网格头;
stage2 解冻骨干 + 低 LR 微调。正则:类别加权 + label smoothing + weight decay + 光度增强。
数据:仅 labels/*.json 真实手标(../Dataset 的实车帧),按 VAL_EVERY 留出真实验证集。
标签:centers→cone(类1),guides→引导员(类2);远处未点选格保持 bg(抑制地平线)。
输出 fomo.onnx(1×4×8×8)。用法(TC4D7,fomo/ 下): python fomo_train.py
"""
import json
from pathlib import Path
import numpy as np, torch, torch.nn as nn, torch.optim as optim
from torch.utils.data import Dataset, DataLoader
from torchvision import transforms
from PIL import Image
import onnx
from onnxsim import simplify
from fomo_model import FomoModel, NUM_CLASSES, GRID

IMG = 128
DEVICE = torch.device("cuda" if torch.cuda.is_available() else "cpu")
HERE = Path(__file__).parent
LAB = HERE / "labels"; REAL = HERE.parent / "Dataset"
MEAN = [0.485, 0.456, 0.406]; STD = [0.229, 0.224, 0.225]
norm = transforms.Normalize(MEAN, STD)
# 相机 AE 现场可调(P32.6/P32.7 键调基准),亮度会漂;加大光度增广让模型对曝光鲁棒。
# brightness/contrast 拉到 ±0.5/0.4(原 0.2),覆盖现场 AE 常用区间;数据也应跨曝光补采。
photo = transforms.ColorJitter(0.5, 0.4, 0.3, 0.05)

VAL_EVERY = 5            # 每 5 张真实图留 1 张做验证(不参与训练)
CLS_CONE = 1; CLS_GUIDE = 2      # 与固件 fomo_detect 解码通道一致


def _real_grid(j):
    """读一张真实标注 json → (图路径, 8×8 网格 int64)。找不到图返回 None。"""
    d = json.load(open(j)); img = None
    for ext in (".bmp", ".png", ".jpg", ".jpeg"):
        q = REAL / (j.stem + ext)
        if q.exists(): img = q; break
    if img is None: return None
    g = np.zeros((GRID, GRID), np.int64)
    for (x, y) in d.get("centers", []):                   # 锥桶格
        cx = min(GRID - 1, int(x / d["w"] * GRID)); cy = min(GRID - 1, int(y / d["h"] * GRID))
        g[cy, cx] = CLS_CONE
    for (x, y) in d.get("guides", []):                    # 引导员格(后写,冲突时覆盖为 guide)
        cx = min(GRID - 1, int(x / d["w"] * GRID)); cy = min(GRID - 1, int(y / d["h"] * GRID))
        g[cy, cx] = CLS_GUIDE
    return (str(img), g)


class RealDS(Dataset):
    """split='train'/'val':纯真实手标,按 VAL_EVERY 划分。"""
    def __init__(self, split):
        self.items = []; self.train = (split == "train")
        for k, j in enumerate(sorted(LAB.glob("*.json"))):
            it = _real_grid(j)
            if it is None: continue
            is_val = (k % VAL_EVERY == 0)
            if (split == "val") == is_val:
                self.items.append(it)
        print(f"  {split}: {len(self.items)} 张真实图")

    def __len__(self): return len(self.items)

    def __getitem__(self, i):
        ip, g = self.items[i]
        im = Image.open(ip).convert("RGB").resize((IMG, IMG), Image.BILINEAR)
        if self.train: im = photo(im)
        t = norm(transforms.functional.to_tensor(im))
        return t, torch.from_numpy(g)


def _rp(pred, tgt, cls):
    c, p = (tgt == cls), (pred == cls)
    tp = (c & p).sum().item(); fn = (c & ~p).sum().item(); fp = (~c & p).sum().item()
    return tp / (tp + fn + 1e-9), tp / (tp + fp + 1e-9)


def metrics(out, tgt):
    pred = out.argmax(1)
    cr, cp = _rp(pred, tgt, CLS_CONE)                     # cone 格 recall/precision
    gr, gp = _rp(pred, tgt, CLS_GUIDE)                    # guide 格 recall/precision
    return cr, cp, gr, gp


def run(model, dl, opt, crit, train):
    model.train(train); ls = 0.0; CR = CP = GR = GP = 0.0; n = 0
    with torch.set_grad_enabled(train):
        for x, y in dl:
            x, y = x.to(DEVICE), y.to(DEVICE)
            out = model(x); loss = crit(out, y)
            if train:
                opt.zero_grad(); loss.backward(); opt.step()
            ls += loss.item(); cr, cp, gr, gp = metrics(out, y)
            CR += cr; CP += cp; GR += gr; GP += gp; n += 1
    n = max(n, 1)
    return ls / n, CR / n, CP / n, GR / n, GP / n


if __name__ == "__main__":
    tr = DataLoader(RealDS("train"), batch_size=32, shuffle=True, num_workers=2)
    va = DataLoader(RealDS("val"), batch_size=32, num_workers=0)
    print(f"train {len(tr.dataset)}  val {len(va.dataset)}  (纯实车)")
    if len(tr.dataset) == 0:
        raise SystemExit("[!] labels/ 无可用标注 → 先跑 annotate_grid.py 标注实车图")

    model = FomoModel(NUM_CLASSES).to(DEVICE)
    bp = HERE / "cls_backbone.pth"
    if bp.exists():
        model.features.load_state_dict(torch.load(bp, map_location=DEVICE)); print("迁移骨干 loaded")
    else:
        print("[!] 无 cls_backbone.pth → 骨干随机初始化(建议先跑 pretrain_cls.py)")

    # bg/cone/guide/other 加权(稀疏正类上调;实测再调)
    w = torch.tensor([1.0, 3.5, 3.5, 3.5]).to(DEVICE)
    crit = nn.CrossEntropyLoss(weight=w, label_smoothing=0.05)

    def log(tag, ep, tot):
        l, cr, cp, gr, gp = run(model, tr, opt, crit, True)
        _, vcr, vcp, vgr, vgp = run(model, va, None, crit, False)
        if (ep + 1) % 5 == 0:
            print(f"[{tag} {ep+1}/{tot}] loss {l:.3f} | val cone R {vcr:.2f} P {vcp:.2f} "
                  f"| val guide R {vgr:.2f} P {vgp:.2f}")

    print("--- stage1:冻结骨干,训网格头 ---")
    model.freeze_backbone(True)
    opt = optim.Adam(filter(lambda p: p.requires_grad, model.parameters()), lr=2e-3, weight_decay=1e-4)
    for ep in range(40): log("s1", ep, 40)

    print("--- stage2:解冻骨干,低 LR 微调 ---")
    model.freeze_backbone(False)
    opt = optim.Adam(model.parameters(), lr=2e-4, weight_decay=1e-4)
    for ep in range(40): log("s2", ep, 40)

    model.eval()
    dummy = torch.randn(1, 3, IMG, IMG).to(DEVICE)
    with torch.no_grad():
        torch.onnx.export(model, dummy, "fomo.onnx", export_params=True, opset_version=13,
                          do_constant_folding=True, input_names=['input'], output_names=['grid'])
    m = onnx.load("fomo.onnx"); ms, ok = simplify(m, skip_fuse_bn=True)
    if ok: onnx.save(ms, "fomo.onnx"); print(f"fomo.onnx 导出+简化完成 (输出 1x{NUM_CLASSES}x8x8)")
    else: print("fomo.onnx 导出完成(简化失败,不影响)")
