/*
 * cone_events.h  (TC4 侧 · 去程锥桶事件序列 = 绕锥拓扑 + 里程标记)
 *
 * 去程(FOLLOW)跟随引导员的同时,旁路记录"经过每个锥桶时它在哪一侧 + 当时累计里程"的
 * 有序序列——绕锥拓扑指纹(左/右…)加上里程锚点。返程(RETURN)按"镜像里程"就近匹配
 * (带 ±容差),取该桶的期望侧,配合 TC264 里程计回放让视觉纠偏复现正确绕锥。
 *
 * 为何用里程匹配而非纯反序计数:去程/返程地面条件(打滑等)不一致,同一物理点两趟里程
 * 读数会有出入;用"就近 + ±百分比容差"匹配比纯计数更抗漏检/多检,不易整段错位。
 *
 * 掉头 180° 后同一锥桶的所在侧镜像翻转,故返程"期望侧 = -去程侧"。
 * 里程由大脑用 TELE 速度×dt 积分得到(cm);精度足够配 ±容差使用。
 *
 * 作者:(软件手,伦敦)/ Claude Code 起草
 * 日期:2026-08-15
 * 状态:v0.2(过桶面积阈值/回落比例/里程容差需实车标定;镜像翻转与里程映射需实车验证)
 */
#ifndef CONE_EVENTS_H
#define CONE_EVENTS_H

#include "zf_common_typedef.h"
#include "cone_detect.h"

#define CONE_EVENTS_MAX (10U)   /* 赛道 7 桶 + 余量 */

typedef struct
{
    int8   side;      /* 经过时锥桶所在:-1=画面左侧, +1=画面右侧 */
    int16  offset;    /* 最近时刻的 offset_px */
    uint16 area;      /* 最近时刻的面积(近似远近) */
    uint16 dist_cm;   /* 去程经过该桶(最近时刻)的累计里程,cm */
} cone_event_t;

/* ---- 去程:记录 ---- */
void  cone_events_reset(void);                                 /* 进入 FOLLOW 前清空 */
void  cone_events_update(const cone_list_t *cones, uint16 travel_cm); /* 每帧喂:多锥桶结果 + 当前累计里程 */
uint8 cone_events_count(void);
const cone_event_t *cone_events_get(uint8 i);

/* ---- 返程:按镜像里程就近匹配 ---- */
/* 传入"返程当前位置换算到去程里程坐标"的值 fwd_cm,返回最匹配那个桶的期望侧(已镜像翻转);
 * 容差内无匹配返回 0。容差 = max(EV_MATCH_TOL_MIN, 该桶去程里程 × EV_MATCH_TOL_PCT%)。 */
int8  cone_events_expect_side_at(uint16 fwd_cm);

#endif /* CONE_EVENTS_H */
