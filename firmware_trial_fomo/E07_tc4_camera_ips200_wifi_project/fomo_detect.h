/*
 * fomo_detect.h  (TC4 主工程 · FOMO 网格检测)  —— Round3 备稿(firmware_trial_fomo)
 *
 * PPU 一次前向 → 3×8×8 网格热力图;本模块整帧喂图、解码网格 → 锥桶像素坐标 → 填 cone_list。
 * 替代"色块 cone_detect + PPU 分类校验":色块不再出框,定位直接由 NN 网格给出。
 * 网格类别:0=background 1=cone 2=other;每格约占全帧 1/8。
 *
 * 注:white_cover(白纸返程信号)不由本模块产生 —— 主循环仍调 cone_detect_process 取 white_cover,
 *     再由 fomo_detect 覆盖 cone_list 的框(保留 white_cover)。
 *
 * 作者:(软件手,伦敦)/ Claude Code 起草   日期:2026-08-16   状态:v0.1(staged)
 */
#ifndef FOMO_DETECT_H
#define FOMO_DETECT_H

#include "zf_common_typedef.h"
#include "cone_detect.h"     /* cone_list_t / cone_blob_t / CONE_MAX */

void  fomo_detect_init(void);   /* 启动 PPU(PpuInterface_startPpu) */

/* 整帧 frame(RGB565,w×h=SCC8660_W/H)喂 PPU → 解码网格 → 填 list(仅 count/blob,保留 white_cover)。
 * 返回检测到的锥桶数。 */
uint8 fomo_detect(const uint16 *frame, uint16 w, uint16 h, cone_list_t *list);

#endif /* FOMO_DETECT_H */
