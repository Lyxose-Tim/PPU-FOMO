"""
fomo_model.py  —  Round3 FOMO 共享模型定义。
骨干与 Round-2 分类器一致(4×[Conv3x3+ReLU6+MaxPool] → 8×8×64,对应 128 输入)。
 - ClsModel:骨干 + 8×8 卷积头 → 1×1×C(用于 pretrain_cls.py 预训练骨干)。
 - FomoModel:骨干 + 1×1 卷积头 → C×8×8 网格热力图(FOMO 检测)。
两者 features 同结构 → 可把分类骨干权重迁移进 FOMO 并冻结。
"""
import torch.nn as nn

NUM_CLASSES = 4          # 0=background 1=cone 2=guide(引导员标识) 3=other
GRID = 8                 # 128/16 = 8;每格约 16px


def make_features():
    return nn.Sequential(
        nn.Conv2d(3, 8, 3, padding=1, bias=True),  nn.ReLU6(True), nn.MaxPool2d(2),   # 128→64
        nn.Conv2d(8, 16, 3, padding=1, bias=True), nn.ReLU6(True), nn.MaxPool2d(2),   # 64→32
        nn.Conv2d(16, 32, 3, padding=1, bias=True), nn.ReLU6(True), nn.MaxPool2d(2),  # 32→16
        nn.Conv2d(32, 64, 3, padding=1, bias=True), nn.ReLU6(True), nn.MaxPool2d(2),  # 16→8
    )


class ClsModel(nn.Module):
    """整图分类器(同 Round-2 TinyMobileCNN),仅用于预训练骨干。"""
    def __init__(self, num_classes=NUM_CLASSES):
        super().__init__()
        self.features = make_features()
        self.head = nn.Conv2d(64, num_classes, kernel_size=GRID, bias=True)  # 8×8→1×1

    def forward(self, x):
        x = self.features(x)
        x = self.head(x)
        if self.training:
            x = x.squeeze(-1).squeeze(-1)
        return x


class FomoModel(nn.Module):
    """FOMO:骨干 + 1×1 头 → (N, C, 8, 8) 每格类别分数。"""
    def __init__(self, num_classes=NUM_CLASSES):
        super().__init__()
        self.features = make_features()
        self.head = nn.Conv2d(64, num_classes, kernel_size=1, bias=True)     # 每格独立 1×1

    def forward(self, x):
        x = self.features(x)
        x = self.head(x)            # (N, C, 8, 8)
        return x

    def freeze_backbone(self, freeze=True):
        for p in self.features.parameters():
            p.requires_grad = not freeze
