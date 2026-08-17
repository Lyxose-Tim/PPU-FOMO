"""
fomo_train.py  —  训练 TinyFOMO(8×8×3 网格)。
迁移+冻结:加载 cls_backbone.pth 到骨干、冻结 → stage1 只训网格头;
stage2 解冻骨干 + 低 LR 微调(把分类特征适配到检测)。正则:类别加权 + label smoothing + weight decay。
数据:data/{train,val} 合成(png+npy 网格)+ labels/*.json 真实手标(若有,并入 train)。
输出 fomo.onnx(1×3×8×8)。用法(TC4D7,fomo/ 下): python fomo_train.py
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
DATA = HERE / "data"; LAB = HERE / "labels"; REAL = HERE.parent / "Dataset"
MEAN = [0.485, 0.456, 0.406]; STD = [0.229, 0.224, 0.225]
norm = transforms.Normalize(MEAN, STD)
photo = transforms.ColorJitter(0.2, 0.2, 0.2, 0.05)


class GridDS(Dataset):
    def __init__(self, split, train=True):
        self.items = []
        for npy in sorted((DATA / split).glob("*.npy")):
            self.items.append((str(npy.with_suffix(".png")), str(npy)))
        if split == "train":                                 # 真实手标并入 train
            for j in sorted(LAB.glob("*.json")):
                d = json.load(open(j)); img = None
                for ext in (".bmp", ".png", ".jpg", ".jpeg"):
                    q = REAL / (j.stem + ext)
                    if q.exists(): img = q; break
                if img is None: continue
                g = np.zeros((GRID, GRID), np.int8)
                for (x, y) in d["centers"]:
                    cx = min(GRID - 1, int(x / d["w"] * GRID)); cy = min(GRID - 1, int(y / d["h"] * GRID))
                    g[cy, cx] = 1
                self.items.append((str(img), g))
        self.train = train

    def __len__(self): return len(self.items)

    def __getitem__(self, i):
        ip, gi = self.items[i]
        im = Image.open(ip).convert("RGB").resize((IMG, IMG), Image.BILINEAR)
        g = np.load(gi) if isinstance(gi, str) else gi
        if self.train: im = photo(im)
        t = norm(transforms.functional.to_tensor(im))
        return t, torch.from_numpy(g.astype(np.int64))


def metrics(out, tgt):
    pred = out.argmax(1)
    ct, cp = (tgt == 1), (pred == 1)
    tp = (ct & cp).sum().item(); fn = (ct & ~cp).sum().item(); fp = (~ct & cp).sum().item()
    return tp / (tp + fn + 1e-9), tp / (tp + fp + 1e-9)     # cone 格 recall, precision


def run(model, dl, opt, crit, train):
    model.train(train); ls = R = P = 0.0; n = 0
    with torch.set_grad_enabled(train):
        for x, y in dl:
            x, y = x.to(DEVICE), y.to(DEVICE)
            out = model(x); loss = crit(out, y)
            if train:
                opt.zero_grad(); loss.backward(); opt.step()
            ls += loss.item(); r, p = metrics(out, y); R += r; P += p; n += 1
    return ls / n, R / n, P / n


if __name__ == "__main__":
    tr = DataLoader(GridDS("train", True), batch_size=64, shuffle=True, num_workers=2)
    va = DataLoader(GridDS("val", False), batch_size=64, num_workers=2)
    print(f"train {len(tr.dataset)}  val {len(va.dataset)}")

    model = FomoModel(NUM_CLASSES).to(DEVICE)
    bp = HERE / "cls_backbone.pth"
    if bp.exists():
        model.features.load_state_dict(torch.load(bp, map_location=DEVICE)); print("迁移骨干 loaded")
    else:
        print("[!] 无 cls_backbone.pth → 骨干随机初始化(建议先跑 pretrain_cls.py)")

    w = torch.tensor([0.5, 5.0, 5.0]).to(DEVICE)             # bg/cone/other 加权(cone/other 稀疏)
    crit = nn.CrossEntropyLoss(weight=w, label_smoothing=0.05)

    print("--- stage1:冻结骨干,训网格头 ---")
    model.freeze_backbone(True)
    opt = optim.Adam(filter(lambda p: p.requires_grad, model.parameters()), lr=2e-3, weight_decay=1e-4)
    for ep in range(40):
        l, r, p = run(model, tr, opt, crit, True); _, vr, vp = run(model, va, None, crit, False)
        if (ep + 1) % 5 == 0: print(f"[s1 {ep+1}/40] tr_loss {l:.3f} | val cone recall {vr:.2f} prec {vp:.2f}")

    print("--- stage2:解冻骨干,低 LR 微调 ---")
    model.freeze_backbone(False)
    opt = optim.Adam(model.parameters(), lr=2e-4, weight_decay=1e-4)
    for ep in range(20):
        l, r, p = run(model, tr, opt, crit, True); _, vr, vp = run(model, va, None, crit, False)
        if (ep + 1) % 5 == 0: print(f"[s2 {ep+1}/20] tr_loss {l:.3f} | val cone recall {vr:.2f} prec {vp:.2f}")

    model.eval()
    dummy = torch.randn(1, 3, IMG, IMG).to(DEVICE)
    with torch.no_grad():
        torch.onnx.export(model, dummy, "fomo.onnx", export_params=True, opset_version=13,
                          do_constant_folding=True, input_names=['input'], output_names=['grid'])
    m = onnx.load("fomo.onnx"); ms, ok = simplify(m, skip_fuse_bn=True)
    if ok: onnx.save(ms, "fomo.onnx"); print("fomo.onnx 导出+简化完成 (输出 1x3x8x8)")
    else: print("fomo.onnx 导出完成(简化失败,不影响)")
