"""
fomo_quantize.py  —  自包含 INT8 静态量化(改自 stock quantize_model.py)。
输入 fomo.onnx(1×4×8×8 输出),校准图用 ../Dataset 的实车整帧;把归一化折进输入、接受原始 uint8。
产出 model_int8_act_int8_w.onnx,供 onnx2c 编成 model.c。用法(TC4D7,fomo/ 下): python fomo_quantize.py
"""
import os, sys, random
import numpy as np
import onnx
from onnx import TensorProto, numpy_helper
from PIL import Image
from torchvision import transforms as T
from onnxruntime.quantization import (quantize_static, quant_pre_process, QuantType,
                                      QuantFormat, CalibrationDataReader, CalibrationMethod)
import onnxruntime as ort

MODEL_INPUT = "fomo.onnx"
MODEL_PRE = "_fomo_pre.onnx"; MODEL_TEMP = "_fomo_qdq.onnx"
MODEL_OUTPUT = "model_int8_act_int8_w.onnx"
CALIB_DIR = "../Dataset"                 # 实车整帧校准图(弃用合成 data/train)
IMG = 128
MEAN = [0.485, 0.456, 0.406]; STD = [0.229, 0.224, 0.225]
NUM_CALIB = 20
_ms = float(np.mean(MEAN)); _ss = float(np.mean(STD))
CALIB_SCALE = np.float32(1.0 / (255.0 * _ss)); CALIB_ZP = np.uint8(round(_ms * 255))


class Reader(CalibrationDataReader):
    def __init__(self, name):
        self.name = name
        self.tf = T.Compose([T.Resize((IMG, IMG)), T.ToTensor(),
                             T.Normalize(mean=[_ms]*3, std=[_ss]*3)])
        exts = {".jpg", ".png", ".bmp", ".jpeg"}
        allimg = []
        for r, ds, fs in os.walk(CALIB_DIR):
            ds[:] = [d for d in ds if d != "_rejected"]      # 跳过 w 键剔除的无效图
            for f in fs:
                if os.path.splitext(f)[1].lower() in exts: allimg.append(os.path.join(r, f))
        if not allimg: sys.exit(f"no calib images in {CALIB_DIR}")
        self.paths = random.sample(allimg, min(NUM_CALIB, len(allimg))); self.i = 0

    def get_next(self):
        if self.i >= len(self.paths): return None
        t = self.tf(Image.open(self.paths[self.i]).convert("RGB")); self.i += 1
        return {self.name: t.unsqueeze(0).numpy()}

    def rewind(self): self.i = 0


def patch_input_uint8(out_path):
    model = onnx.load(MODEL_TEMP); g = model.graph; inp = g.input[0].name
    q = next(n for n in g.node if n.op_type == "QuantizeLinear" and n.input[0] == inp)
    dq = next(n for n in g.node if n.op_type == "DequantizeLinear" and n.input[0] == q.output[0])
    old = {q.input[1], q.input[2], dq.input[1], dq.input[2]}
    for i in range(len(g.initializer) - 1, -1, -1):
        if g.initializer[i].name in old: del g.initializer[i]
    SC, ZP = "__in_scale__", "__in_zp__"
    g.initializer.append(numpy_helper.from_array(CALIB_SCALE, name=SC))
    g.initializer.append(numpy_helper.from_array(CALIB_ZP, name=ZP))
    dq.input[0] = inp; dq.input[1] = SC; dq.input[2] = ZP
    for a in list(dq.attribute):
        if a.name == "axis": dq.attribute.remove(a)
    g.node.remove(q)
    for vi in list(g.value_info):
        if vi.name == q.output[0]: g.value_info.remove(vi)
    it = g.input[0].type.tensor_type
    it.elem_type = TensorProto.UINT8; it.shape.dim[0].dim_value = 1; it.shape.dim[0].ClearField("dim_param")
    onnx.checker.check_model(model); onnx.save(model, out_path)
    print(f"  input DQ scale={CALIB_SCALE:.6f} zp={CALIB_ZP} (uint8 输入)")


if __name__ == "__main__":
    sess = ort.InferenceSession(MODEL_INPUT, providers=["CPUExecutionProvider"])
    name = sess.get_inputs()[0].name
    print("[0] pre-process"); quant_pre_process(MODEL_INPUT, MODEL_PRE)
    print("[1] quantize")
    quantize_static(model_input=MODEL_PRE, model_output=MODEL_TEMP,
                    calibration_data_reader=Reader(name), calibrate_method=CalibrationMethod.MinMax,
                    quant_format=QuantFormat.QDQ, activation_type=QuantType.QInt8,
                    weight_type=QuantType.QInt8, extra_options={"UseQDQContribOps": True})
    print("[2] patch input"); patch_input_uint8(MODEL_OUTPUT)
    for f in (MODEL_PRE, MODEL_TEMP):
        try: os.remove(f)
        except OSError: pass
    print(f"Done -> {MODEL_OUTPUT}")
