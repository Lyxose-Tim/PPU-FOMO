/*
 * cone_detect.h  (TC4 侧 · 黄色锥桶检测 · 多斑块)
 *
 * 单遍扫描 RGB565 帧,逐列累计橙红像素;再按"列直方图"聚类,把在 x 方向分开的
 * 多个橙红斑块分离成多个锥桶(cone_list_t,左→右排序)。用引导员检测器现成的
 * HSV 转换(vision_rgb565_to_hsv)。引导员是青黑色,橙红阈值天然排除。
 * 与引导员跟踪同帧调用(建议放空闲核 Core2)。
 *
 * 兼容:cone_list_dominant() 从多锥桶结果里取"主锥桶"(最近/面积最大),
 * 供状态机现有单锥桶避障逻辑直接使用。
 *
 * 作者:(软件手,伦敦)/ Claude Code 起草
 * 日期:2026-08-14
 * 状态:v0.2(多斑块;橙红 HSV 阈值/聚类参数需实车标定;连通域精分为后续升级)
 */
#ifndef CONE_DETECT_H
#define CONE_DETECT_H

#include "zf_common_typedef.h"

#define CONE_MAX (6U)   /* 一帧最多输出的锥桶数(赛道 7 桶,画面内一般 ≤ 数个) */

/* 单个锥桶斑块(按 x 方向聚类分离出来的一团橙红)。 */
typedef struct
{
    int16  center_x;     /* 斑块质心 x(像素) */
    int16  center_y;     /* 斑块质心 y(越大=越靠画面下方=越近) */
    int16  offset_px;    /* center_x - width/2, + = 画面右侧 */
    uint16 width_px;     /* 斑块 x 跨度 */
    uint16 height_px;    /* 斑块 y 跨度 */
    uint32 area_px;      /* 黄色像素数(近似远近:越大越近) */
} cone_blob_t;

/* 一帧的多锥桶结果(blob[0..count-1] 按 center_x 从左到右排序)。 */
typedef struct
{
    uint8       count;              /* 有效斑块数 0..CONE_MAX */
    uint8       white_cover;        /* 全画面被纯白覆盖(引导员出示白纸的返程触发信号):1=是 */
    cone_blob_t blob[CONE_MAX];
} cone_list_t;

/* 兼容旧接口:单主锥桶(= 最近/面积最大的那个)。 */
typedef struct
{
    uint8  present;      /* 是否检测到锥桶 */
    int16  center_x;
    int16  center_y;
    int16  offset_px;    /* center_x - width/2, + = 画面右侧 */
    uint16 width_px;
    uint16 height_px;
    uint32 area_px;
} cone_result_t;

/* 多锥桶检测:列直方图聚类 → list(左→右排序,最多 CONE_MAX 个)。 */
void cone_detect_process(const uint16 *rgb565, uint16 width, uint16 height, cone_list_t *list);

/* 从多锥桶结果取"主锥桶"(面积最大;并列取更靠下=更近)→ out。空则 present=0。 */
void cone_list_dominant(const cone_list_t *list, cone_result_t *out);

#endif /* CONE_DETECT_H */
