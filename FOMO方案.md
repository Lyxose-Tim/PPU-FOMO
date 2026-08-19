# FOMO 网格检测方案(Round 3 · 另起炉灶)

> 目标:摆脱"整图分类 + 色块出框"的间接路线,用 **FOMO**(Faster Objects More Objects)让 PPU **一次前向直接给出锥桶定位**。全部自包含在 `PPU_cone/fomo/`,不动现有可用方案。

## 1. 思路:为什么 FOMO
- 逐飞 PPU 例程是**整图分类**,做不了定位;Round1-2 的"色块出框 + PPU 分类校验"能用但依赖色块召回。
- 报告里的 **FOMO**:轻量骨干输出 **n×n×c 空间热力图**,每格判"这里有没有锥桶中心"——**无 anchor / 无 NMS / 无边界框回归**,内存极小,天然多目标。
- **关键**:FOMO ≈ 把已验证 TinyMobileCNN 的**头从 8×8 核(坍成 1×1)换成 1×1 核(保留 8×8 网格)**。同算子集,`onnx2c` 已核实完全支持 → 低风险复用已验证管线,却拿到真定位。

## 2. 模型(`fomo_model.py`)
- 骨干 = Round-2 分类骨干:4×[Conv3×3+ReLU6+MaxPool],128→8×8×64。
- 头 = `Conv2d(64, 4, kernel_size=1)` → 输出 **1×4×8×8**(每格 4 类分数:**0=bg 1=cone 2=guide(引导员) 3=other**)。
- 每格约 **16px**;整帧 160×120 缩到 128×128 喂入 → 网格覆盖全画面。
- **引导员标识(青黑圆)** 作为第 2 类同帧定位,供去程事件流建图;跟随转向仍由彩色 `vision_detector` 提供(双路)。

## 3. 迁移 + 冻结 + 正则(参数冻结落地)
- `pretrain_cls.py`:用 Round-2 分类裁剪(`../traffic_img`)预训练骨干 → `cls_backbone.pth`(自包含,不改 `model_train/`)。
- `fomo_train.py` 两段训练:
  1. **加载骨干、冻结**,只训 1×1 网格头(迁移学习/参数冻结);
  2. **解冻骨干 + 低 LR 微调**(把分类特征适配到检测——真正有用的"深层微调";注:CV 的 backward-transfer 是持续学习度量,此处不适用)。
- 正则:**类别加权**(bg/cone/other = 0.5/5/5,cone/other 格稀疏)+ **label smoothing 0.05** + **weight decay 1e-4** + 训练时光度增强。

## 4. 数据(**纯实车,已弃用合成图**)
- 合成图(`fomo_synth.py` / `data/`)训/验反馈差,**已弃用**;`fomo_synth.py` 仅留历史参考。
- 数据源 = `../Dataset` 的实车帧(已并入 `picture set` 的 1510 张)。训练/验证/量化校准**全部读实车图**。
- `annotate_grid.py`:**Tkinter 点选工具** —— **左键=锥桶中心、右键=引导员标识**,`w`=删无效图(移入 `Dataset/_rejected/`),`a/d/s`=上一张/保存下一张/无目标。存 `labels/*.json`:`{"w","h","centers":[…],"guides":[…]}`。**可续标、可先标一批**。
- `fomo_train.py` 按 `VAL_EVERY=5` 从手标图留出真实验证集;`centers→cone(1)`、`guides→guide(2)`;远处未点选格保持 bg。

## 5. 导出 + 部署
- `fomo_train.py` → `fomo.onnx`(opset13,1×4×8×8)。
- `fomo_quantize.py` → INT8 `model_int8_act_int8_w.onnx`(uint8 输入)。
- `onnx2c ... > model.c`(输出 1×4×8×8)。
- **板端(落到 `TC4_vision` 主工程)**:
  - `inter_core_comm`:`MODEL_RESULT_SIZE` 改 4×8×8=**256**;喂图改**整帧 resize 到 128**。
  - `Ppu_Main`:`model_output[256]` + 等 `image_ready` 握手,一次前向出网格。
  - `fomo_detect.c`:解码网格 → **cone 通道**聚类→填 `cone_list`、**guide 通道**聚类→填 `guide_list`(格≈16px)→ 映射回原帧像素。**本路径内替代 `cone_detect`+`cone_verify`**。

## 6. 结果(真实手标并入重训 · Round3.1)
- **数据**:合成 1700 全帧 + **真实手标 156 张**(队友操场实车画面,`annotate_grid.py` 点选锥桶中心)。真实图**过采样 ×6** 修合成主导的域差;留出 **32 张真实图做 real-val**(不参与训练,量真实性能)。远处锥桶**有意不标** → 该格为 bg,训练学会"抑制地平线远景"(正好反制 Round2 把远处红跑道判成锥桶的失败)。
- **两段训练**(冻结骨干训头 → 解冻低 LR 微调,stage2=40ep):类别加权 `bg/cone/other=1.0/3.5/3.5`(比 0.5/5/5 提精度、比 1.0/2.5/2.5 保召回)+ label smoothing 0.05 + weight decay 1e-4。
- **调参对照**(cone-格,per-cell):

  | 权重 | 合成 val R/P | **真实 val R/P** |
  |---|---|---|
  | 0.5/5/5(初) | 0.81 / 0.23 | 未测 |
  | 1.0/2.5/2.5 | 0.46 / 0.49 | 0.43 / 0.65 |
  | **1.0/3.5/3.5(采用)** | 0.59 / 0.42 | **0.55 / 0.54** |

- **导出(旧 3 类轮次记录)**:`fomo.onnx` → INT8(uint8 输入)→ `onnx2c` → `model.c`(`x_data_dim=[1,3,8,8]`,`N=192`)。**新 4 类纯实车轮次重训后应为 `[1,4,8,8]`、`N=256`,精度待重测。**
- **⚠️ 诚实说明**:real-val 是 **per-cell** 召回;板端 `fomo_detect` **聚类每簇只需 1 格命中**即出一个锥桶,故**per-锥桶召回高于 0.55**,尤其近处大锥桶跨多格更易命中。当前是"链路打通 + 真实数据初步重训"的可用版本,**非最终精度**。进一步提升的**首要杠杆是真实标注数量**(现 156 张),而非继续调超参;其次上板用 `model_run_time` 核实实时预算、按现场表现微调 `FOMO_CONE_MARGIN`(默认 0.0=纯 argmax,调大更保守)。

## 6b. 固件集成(`firmware_trial_fomo/`,已备稿)
- PPU 子工程:`inter_core_comm.h` `MODEL_RESULT_SIZE=256`;`Ppu_Main.c` `model_output[256]` + **等 `image_ready` 再前向**握手;`model.c` 换成 FOMO 4 类 grid 版(N=256)。
- 主工程:`inter_core_comm.h` `MODEL_RESULT_SIZE=256`;新增 `fomo_detect.c/.h`(整帧最近邻 resize→128 喂图、等结果、每格 argmax、4 邻接聚类;**cone 通道→`cone_list`、guide 通道→`guide_list`**、映射回原帧像素);`Cpu0_Main.c` 加 `fomo_detect_init()`(启 PPU)+ 主循环 `fomo_detect()`(保留 `cone_detect_process` 只取 `white_cover` 白纸信号)。
- **你的动作**:在 ACS 重编 PPU 子工程 + 主工程,上板实测。

## 7. FOMO vs 色块+分类(定性)
| 维度 | 色块+PPU分类(Round1-2) | FOMO 网格(Round3) |
|---|---|---|
| 定位 | 色块出框(依赖色块召回) | NN 直接出网格中心,不依赖色块 |
| 推理 | 每候选框一次(N 次/帧) | **一次/帧** |
| 多目标 | 靠色块分框 | 天然多格 |
| 误检 | NN 逐框鉴别 | NN 每格鉴别(红跑道格判 bg) |
| 定位精度 | 色块框级 | 16px 网格(不够可上 8px/16×16) |
| 依赖 | 色块阈值 + NN | 仅 NN(+整帧预处理) |

## 8. 使用(TC4D7 环境,`PPU_cone/fomo/`)
```bash
python pretrain_cls.py     # 预训练骨干 → cls_backbone.pth(用 ../traffic_img 真实裁剪)
python annotate_grid.py    # (需GUI)手标实车图:左键锥桶/右键引导员 → labels/
python fomo_train.py       # 纯实车 · 迁移+冻结+两段训练 → fomo.onnx(1×4×8×8)
python fomo_quantize.py    # INT8(实车校准)→ model_int8_act_int8_w.onnx
..\model_train\onnx2c-accelerated_v1_0_7\onnx2c.exe .\model_int8_act_int8_w.onnx --arcppu256 --memconfig=105 -punionize > model.c
```
之后把 `model.c`(N=**256**)+ 固件改动上板(重编 PPU + 实测)。**已不再跑 `fomo_synth.py`。**
