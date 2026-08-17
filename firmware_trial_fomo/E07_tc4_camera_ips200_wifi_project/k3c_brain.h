/*
 * k3c_brain.h  (TC4 侧 · 综合科目主状态机 = "大脑")
 *
 * 消费:引导员跟踪结果(vision_target_t) + TC264 遥测(link_tele_t) + (后续)锥桶。
 * 产出:每帧决定 mode/target_steer/target_speed 并经 tc264_link_send_cmd 发给 TC264 执行。
 * 阶段:IDLE→FOLLOW→AT_PARK→UTURN→RETURN→AT_START→VOICE→DONE(FAULT 兜底)。
 *
 * 作者:(软件手,伦敦)/ Claude Code 起草
 * 日期:2026-08-14
 * 状态:v0.1(FOLLOW 做实;RETURN 视觉纠偏/到发车区判据/VOICE 完成 为 TODO;增益需实车标定)
 */
#ifndef K3C_BRAIN_H
#define K3C_BRAIN_H

#include "zf_common_typedef.h"
#include "vision_detector.h"
#include "tc264_link.h"
#include "cone_detect.h"

typedef enum
{
    BRAIN_IDLE = 0,
    BRAIN_FOLLOW,
    BRAIN_AT_PARK,
    BRAIN_UTURN,
    BRAIN_RETURN,
    BRAIN_AT_START,
    BRAIN_VOICE,
    BRAIN_DONE,
    BRAIN_FAULT
} brain_state_e;

void          k3c_brain_init(void);
void          k3c_brain_stop(void);    /* 强制回 IDLE */
/* 每帧调用:喂引导员目标 + 最新 TELE(tele_valid=是否曾收到有效遥测)。
 * 内部跑状态机并 tc264_link_send_cmd。 */
void          k3c_brain_update(const vision_target_t *guide,
                               const cone_list_t *cones,
                               const link_tele_t *tele, uint8 tele_valid,
                               uint16 dt_ms);   /* dt_ms:上一帧到本帧的间隔,用于里程积分 */
brain_state_e k3c_brain_get_state(void);

#endif /* K3C_BRAIN_H */
