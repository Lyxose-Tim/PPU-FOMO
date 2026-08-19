"""
annotate_grid.py  —  真实图锥桶+引导员中心点选标注工具(Tkinter,stdlib,需 GUI)。
逐张显示 ../Dataset 的实车帧:左键点锥桶中心、右键点引导员标识中心;
保存到 labels/<name>.json(原图像素坐标)。FOMO 训练时把中心映射到 128 输入 → 8×8 网格标签
(cone→类1,guide→类2)。可续标(已标的自动跳过)。

用法(TC4D7 或任意带 tkinter 的 python,在 fomo/ 下): python annotate_grid.py

操作:
  左键     = 加一个锥桶中心(画红点)         → centers
  右键     = 加一个引导员标识中心(画青点)   → guides
  u        = 撤销最后加的点(不分类型,按加入顺序)
  d / →/空格 = 保存本图 + 下一张
  s / n    = 本图无目标(存空,全背景)+ 下一张
  a / ←    = 上一张(重标)
  w        = 删除无效图片(移入 ../Dataset/_rejected/)+ 下一张
  q/Esc    = 退出(进度已存)
"""
import json
import shutil
from pathlib import Path
import tkinter as tk
from PIL import Image, ImageTk

ROOT = Path(__file__).parents[1]
SRC = ROOT / "Dataset"
REJECT = SRC / "_rejected"                 # w 键把无效图移到这里(可逆,非硬删)
LAB = Path(__file__).parent / "labels"
EXTS = (".bmp", ".jpg", ".jpeg", ".png")
SCALE = 4                      # 显示放大倍数(160×120 → 640×480)


class Annotator:
    def __init__(self, root):
        self.root = root
        LAB.mkdir(exist_ok=True)
        self.paths = sorted(p for p in SRC.iterdir()
                            if p.is_file() and p.suffix.lower() in EXTS)
        self.idx = 0
        self.centers = []                  # 锥桶中心
        self.guides = []                   # 引导员标识中心
        self.order = []                    # 加点顺序:'c'=cone / 'g'=guide,供 u 撤销
        self.canvas = tk.Canvas(root, bg="black")
        self.canvas.pack()
        self.info = tk.Label(root, fg="white", bg="#222", anchor="w")
        self.info.pack(fill="x")
        root.bind("<Button-1>", self.click_cone)       # 左键 = 锥桶
        root.bind("<Button-3>", self.click_guide)      # 右键 = 引导员
        root.bind("u", self.undo)
        root.bind("<space>", self.next_save)
        root.bind("<Right>", self.next_save); root.bind("d", self.next_save)
        root.bind("n", self.next_empty);     root.bind("s", self.next_empty)
        root.bind("<Left>", self.prev);      root.bind("a", self.prev)
        root.bind("w", self.reject)
        root.bind("q", lambda e: root.destroy()); root.bind("<Escape>", lambda e: root.destroy())
        self.show()

    def labpath(self, p): return LAB / (p.stem + ".json")

    def show(self):
        while self.idx < len(self.paths) and self.labpath(self.paths[self.idx]).exists():
            self.idx += 1                                   # 跳过已标
        if self.idx >= len(self.paths):
            self.info.config(text="全部标完!"); self.canvas.delete("all"); return
        p = self.paths[self.idx]
        self.im = Image.open(p).convert("RGB")
        self.W, self.H = self.im.size
        disp = self.im.resize((self.W*SCALE, self.H*SCALE))
        self.tk = ImageTk.PhotoImage(disp)
        self.canvas.config(width=disp.width, height=disp.height)
        self.canvas.delete("all")
        self.canvas.create_image(0, 0, anchor="nw", image=self.tk)
        self.centers = []; self.guides = []; self.order = []
        self.redraw()

    def redraw(self):
        self.canvas.delete("pt")
        for (x, y) in self.centers:                          # 锥桶:红点黄边
            X, Y = x*SCALE, y*SCALE
            self.canvas.create_oval(X-4, Y-4, X+4, Y+4, fill="red", outline="yellow", tags="pt")
        for (x, y) in self.guides:                           # 引导员:青点白边(方形区分)
            X, Y = x*SCALE, y*SCALE
            self.canvas.create_rectangle(X-5, Y-5, X+5, Y+5, fill="cyan", outline="white", tags="pt")
        self.info.config(text=f"[{self.idx+1}/{len(self.paths)}] {self.paths[self.idx].name}  "
                               f"锥桶 {len(self.centers)} 引导员 {len(self.guides)} | "
                               f"左键锥桶 右键引导员 u撤销 d/→保存下一张 s无目标 a/←上一张 w删图 q退出")

    def click_cone(self, e):
        self.centers.append((e.x/SCALE, e.y/SCALE)); self.order.append('c'); self.redraw()

    def click_guide(self, e):
        self.guides.append((e.x/SCALE, e.y/SCALE)); self.order.append('g'); self.redraw()

    def undo(self, e):
        if not self.order: return
        kind = self.order.pop()
        if kind == 'c' and self.centers: self.centers.pop()
        elif kind == 'g' and self.guides: self.guides.pop()
        self.redraw()

    def save(self):
        p = self.paths[self.idx]
        json.dump({"w": self.W, "h": self.H, "centers": self.centers, "guides": self.guides},
                  open(self.labpath(p), "w"))

    def next_save(self, e):
        self.save(); self.idx += 1; self.show()

    def next_empty(self, e):
        self.centers = []; self.guides = []; self.order = []; self.save(); self.idx += 1; self.show()

    def prev(self, e):
        self.idx = max(0, self.idx-1)
        # 允许重标:删掉该图已存标签再显示
        lp = self.labpath(self.paths[self.idx])
        if lp.exists(): lp.unlink()
        self.show()

    def reject(self, e):
        """w:无效图 → 移入 _rejected(同时移走其标签),再下一张。"""
        if self.idx >= len(self.paths): return
        p = self.paths[self.idx]
        REJECT.mkdir(exist_ok=True)
        try:
            shutil.move(str(p), str(REJECT / p.name))
        except Exception as ex:
            self.info.config(text=f"移动失败 {p.name}: {ex}"); return
        lp = self.labpath(p)
        if lp.exists(): lp.unlink()
        self.idx += 1; self.show()


if __name__ == "__main__":
    root = tk.Tk(); root.title("FOMO 锥桶+引导员标注")
    Annotator(root); root.mainloop()
