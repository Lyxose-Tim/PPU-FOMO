"""
annotate_grid.py  —  真实图锥桶中心点选标注工具(Tkinter,stdlib,需 GUI)。
逐张显示 ../Dataset 的实车帧,左键点每个锥桶中心;保存到 labels/<name>.json(原图像素坐标)。
FOMO 训练时把中心映射到 128 输入 → 8×8 网格标签。可续标(已标的自动跳过)。

用法(TC4D7 或任意带 tkinter 的 python,在 fomo/ 下): python annotate_grid.py

操作:
  左键  = 加一个锥桶中心(画红点)
  u     = 撤销最后一个点
  空格/→ = 保存本图 + 下一张
  n     = 本图无锥桶(存空,全背景)+ 下一张
  ←     = 上一张(重标)
  q/Esc = 退出(进度已存)
"""
import json
from pathlib import Path
import tkinter as tk
from PIL import Image, ImageTk

ROOT = Path(__file__).parents[1]
SRC = ROOT / "Dataset"
LAB = Path(__file__).parent / "labels"
EXTS = (".bmp", ".jpg", ".jpeg", ".png")
SCALE = 4                      # 显示放大倍数(160×120 → 640×480)


class Annotator:
    def __init__(self, root):
        self.root = root
        LAB.mkdir(exist_ok=True)
        self.paths = sorted(p for p in SRC.iterdir() if p.suffix.lower() in EXTS)
        self.idx = 0
        self.centers = []
        self.canvas = tk.Canvas(root, bg="black")
        self.canvas.pack()
        self.info = tk.Label(root, fg="white", bg="#222", anchor="w")
        self.info.pack(fill="x")
        root.bind("<Button-1>", self.click)
        root.bind("u", self.undo)
        root.bind("<space>", self.next_save); root.bind("<Right>", self.next_save)
        root.bind("n", self.next_empty)
        root.bind("<Left>", self.prev)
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
        self.centers = []
        self.redraw()

    def redraw(self):
        self.canvas.delete("pt")
        for (x, y) in self.centers:
            X, Y = x*SCALE, y*SCALE
            self.canvas.create_oval(X-4, Y-4, X+4, Y+4, fill="red", outline="yellow", tags="pt")
        self.info.config(text=f"[{self.idx+1}/{len(self.paths)}] {self.paths[self.idx].name}  "
                               f"锥桶中心 {len(self.centers)} 个 | 左键加点 u撤销 空格保存下一张 n无锥桶 ←上一张 q退出")

    def click(self, e):
        self.centers.append((e.x/SCALE, e.y/SCALE)); self.redraw()

    def undo(self, e):
        if self.centers: self.centers.pop(); self.redraw()

    def save(self):
        p = self.paths[self.idx]
        json.dump({"w": self.W, "h": self.H, "centers": self.centers},
                  open(self.labpath(p), "w"))

    def next_save(self, e):
        self.save(); self.idx += 1; self.show()

    def next_empty(self, e):
        self.centers = []; self.save(); self.idx += 1; self.show()

    def prev(self, e):
        self.idx = max(0, self.idx-1)
        # 允许重标:删掉该图已存标签再显示
        lp = self.labpath(self.paths[self.idx])
        if lp.exists(): lp.unlink()
        self.show()


if __name__ == "__main__":
    root = tk.Tk(); root.title("FOMO 锥桶中心标注")
    Annotator(root); root.mainloop()
