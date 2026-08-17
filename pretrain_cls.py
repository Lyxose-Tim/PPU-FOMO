"""
pretrain_cls.py  —  自包含预训练骨干(不改 model_train/)。
用 Round-2 分类裁剪数据(../traffic_img,3 类)训 ClsModel,存骨干权重 cls_backbone.pth 供 FOMO 迁移。
加了 weight decay(L2)+ label smoothing 正则。
用法(TC4D7 环境,在 fomo/ 下): python pretrain_cls.py
"""
import torch, torch.nn as nn, torch.optim as optim
from torch.utils.data import DataLoader
from torchvision import datasets, transforms
from fomo_model import ClsModel, NUM_CLASSES

IMG = 128
BATCH = 64
EPOCHS = 60
LR = 1e-3
WD = 1e-4                 # weight decay(L2 正则)
DEVICE = torch.device("cuda" if torch.cuda.is_available() else "cpu")

if __name__ == "__main__":
    tf = transforms.Compose([
        transforms.Resize((IMG, IMG)),
        transforms.ColorJitter(brightness=0.2, contrast=0.15, saturation=0.2, hue=0.1),
        transforms.RandomAffine(degrees=0, translate=(0.05, 0.05)),
        transforms.GaussianBlur((3, 3), sigma=(0.1, 1.0)),
        transforms.ToTensor(),
        transforms.Normalize(mean=[0.485, 0.456, 0.406], std=[0.229, 0.224, 0.225]),
    ])
    ds = datasets.ImageFolder(root="../traffic_img", transform=tf)
    dl = DataLoader(ds, batch_size=BATCH, shuffle=True, num_workers=2)
    print("classes:", ds.classes)     # 期望 ['background','orange_cone','other']

    model = ClsModel(NUM_CLASSES).to(DEVICE)
    crit = nn.CrossEntropyLoss(label_smoothing=0.05)
    opt = optim.Adam(model.parameters(), lr=LR, weight_decay=WD)
    sched = optim.lr_scheduler.StepLR(opt, step_size=25, gamma=0.5)

    model.train()
    for ep in range(EPOCHS):
        tot = cor = 0
        loss_sum = 0.0
        for imgs, labels in dl:
            imgs, labels = imgs.to(DEVICE), labels.to(DEVICE)
            opt.zero_grad()
            out = model(imgs)
            loss = crit(out, labels)
            loss.backward(); opt.step()
            loss_sum += loss.item()
            cor += (out.argmax(1) == labels).sum().item(); tot += labels.size(0)
        print(f"[pretrain] ep {ep+1}/{EPOCHS} loss {loss_sum/len(dl):.4f} acc {100*cor/tot:.1f}%")
        sched.step()

    torch.save(model.features.state_dict(), "cls_backbone.pth")
    print("saved骨干 -> cls_backbone.pth")
