/*
 * k3c_brain.c  (见 k3c_brain.h)
 *
 * FOLLOW:引导员 offset→PD 转向 + 变速跟随;短时丢失保持上次转向续行数帧;全画面白纸覆盖→进停车区。
 * AT_PARK→UTURN(发触发,等 TELE 掉头完成)→RETURN(TODO 视觉纠偏)→AT_START→VOICE→DONE。
 * TC264 侧有"武装"安全闸:未武装即使收到 CMD 也不动,故本机见到引导员即自动进 FOLLOW 是安全的。
 *
 * 作者:(软件手,伦敦)/ Claude Code 起草
 * 日期:2026-08-14
 * 状态:v0.1
 */
#include "k3c_brain.h"
#include "cone_events.h"

/* ==== 可现场标定常量 ==== */
#define BR_FOLLOW_KP_OFFSET   (6)      /* 转向 P:厘转向 / 像素 offset(需标定) */
#define BR_FOLLOW_KD_OFFSET   (8)      /* 转向 D:厘转向 /(像素·帧),抑制抖动/过冲(需标定) */
#define BR_FOLLOW_STEER_LIM   (800)    /* 厘转向上限 ±8.00 */
#define BR_FOLLOW_SPEED_MAX   (60)     /* cm/s 跟随最高速(需标定) */
#define BR_FOLLOW_SPEED_MIN   (25)     /* cm/s 跟随最低速:急弯/接近引导员时 */
#define BR_FOLLOW_LAT_SLOW_NUM (45)    /* 横向减速:每像素|offset|减 NUM/DEN cm/s */
#define BR_FOLLOW_LAT_SLOW_DEN (100)
#define BR_FOLLOW_NEAR_AREA   (2000U)  /* 面积≥此起接近降速(到 BR_PARK_AREA 降到 MIN) */
#define BR_FOLLOW_LOST_COAST  (90U)    /* 引导员短时丢失:保持上次转向续行的最多帧数(≈数秒,按 fps 换算) */
#define BR_PARK_AREA          (4000U)  /* 引导员斑块面积够大=够近(停车/降速判据) */
#define BR_WHITE_HOLD         (8U)     /* 白纸覆盖全画面持续帧数 → 触发进停车区(返程信号) */
#define BR_WHITE_MAX_SPEED    (20)     /* 仅在车已基本停住(<此 cm/s)才认白纸,防行进中误触发 */
#define BR_AT_PARK_TIMEOUT_TICK (150U) /* AT_PARK 等停车超时兜底(帧) */
#define BR_AT_START_TIMEOUT_TICK (150U)/* AT_START 等停车超时兜底(帧,防 TELE 掉后卡死进不了 VOICE) */
#define BR_RETURN_TIMEOUT_TICK  (3000U)/* 返程总超时兜底(帧,防回放不判完成卡死) */
#define BR_RETURN_SPEED_FAST  (90)     /* cm/s 返程直道速度(无引导员在前,可比去程快;实际受速度环 DUTY 上限约束) */
#define BR_RETURN_SPEED_WEAVE (55)     /* cm/s 返程绕近处锥桶时降速 */
#define BR_UTURN_TIMEOUT_TICK (600U)   /* 掉头超时兜底(帧) */
#define BR_CONE_NEAR_AREA     (1200U)  /* 返程:锥桶够近才纠偏/避障 */
#define BR_RETURN_AVOID_KP    (4)      /* 返程避障增益(厘转向/像素) */
#define BR_RETURN_WEAVE_KP      (6)    /* 返程绕锥:厘转向/像素(按 offset 比例) */
#define BR_RETURN_TARGET_OFFSET (40)   /* 返程绕锥:把桶维持在期望侧的目标像素偏移(±,待标定) */

static brain_state_e s_state;
static uint16 s_lost;
static uint16 s_white_hold;    /* 白纸覆盖持续帧计数(返程触发信号) */
static uint16 s_park_ticks;    /* AT_PARK 等停车超时计数 */
static uint16 s_uturn_ticks;
static int32  s_fwd_mm;        /* 去程累计里程(mm,逐帧积分) */
static uint16 s_fwd_total_cm;  /* 去程总里程(离开 FOLLOW 时锁存,cm) */
static int32  s_ret_mm;        /* 返程累计里程(mm,逐帧积分) */
static uint16 s_return_ticks;  /* 返程看门狗计数(防回放不判完成卡死) */
static int16  s_prev_offset;      /* 转向 D 项:上一帧引导员 offset */
static uint8  s_prev_offset_ok;   /* 上一帧 offset 是否有效(引导员连续可见) */
static int16  s_last_follow_steer; /* 最近一次有效跟随转向(短时丢失续行用) */
static int16  s_last_follow_speed; /* 最近一次有效跟随速度 */

void k3c_brain_init(void)
{
    s_state = BRAIN_IDLE;
    s_lost = 0U;
    s_white_hold = 0U;
    s_park_ticks = 0U;
    s_uturn_ticks = 0U;
    s_fwd_mm = 0;
    s_fwd_total_cm = 0U;
    s_ret_mm = 0;
    s_return_ticks = 0U;
    s_prev_offset = 0;
    s_prev_offset_ok = 0u;
    s_last_follow_steer = 0;
    s_last_follow_speed = 0;
    cone_events_reset();
}

void k3c_brain_stop(void)
{
    s_state = BRAIN_IDLE;
    s_white_hold = 0U;
}

/* PD 转向:P 追偏差,D 抑制抖动/过冲。offset_px>0=目标在右→右转(steer 取负,+=左)。 */
static int16 follow_steer_centi(const vision_target_t *g)
{
    int32 d_off = 0;
    int32 s;
    if(s_prev_offset_ok) { d_off = (int32)g->offset_px - (int32)s_prev_offset; }
    s_prev_offset = g->offset_px;
    s_prev_offset_ok = 1u;

    s = -((int32)BR_FOLLOW_KP_OFFSET * (int32)g->offset_px
          + (int32)BR_FOLLOW_KD_OFFSET * d_off);
    if(s >  BR_FOLLOW_STEER_LIM) { s =  BR_FOLLOW_STEER_LIM; }
    if(s < -BR_FOLLOW_STEER_LIM) { s = -BR_FOLLOW_STEER_LIM; }
    return (int16)s;
}

/* 变速跟随:横向偏差大 / 接近引导员 → 降速;居中且远 → 提速。返回 cm/s。 */
static int16 follow_speed_cmps(const vision_target_t *g)
{
    int32 sp;
    int32 aoff;
    if((uint32)g->area_px >= BR_PARK_AREA) { return 0; }   /* 够近 → 停车(触发停车区判定,不撞引导员) */
    sp   = BR_FOLLOW_SPEED_MAX;
    aoff = (g->offset_px >= 0) ? (int32)g->offset_px : -(int32)g->offset_px;

    sp -= (aoff * BR_FOLLOW_LAT_SLOW_NUM) / BR_FOLLOW_LAT_SLOW_DEN;   /* 横向减速 */

    if((uint32)g->area_px >= BR_FOLLOW_NEAR_AREA)                     /* 接近引导员降速 */
    {
        uint32 over = (uint32)g->area_px - BR_FOLLOW_NEAR_AREA;
        uint32 span = (BR_PARK_AREA > BR_FOLLOW_NEAR_AREA)
                        ? (uint32)(BR_PARK_AREA - BR_FOLLOW_NEAR_AREA) : 1u;
        if(over > span) { over = span; }
        sp -= (int32)((over * (uint32)(BR_FOLLOW_SPEED_MAX - BR_FOLLOW_SPEED_MIN)) / span);
    }

    if(sp < BR_FOLLOW_SPEED_MIN) { sp = BR_FOLLOW_SPEED_MIN; }
    if(sp > BR_FOLLOW_SPEED_MAX) { sp = BR_FOLLOW_SPEED_MAX; }
    return (int16)sp;
}

void k3c_brain_update(const vision_target_t *guide, const cone_list_t *cones,
                      const link_tele_t *tele, uint8 tele_valid, uint16 dt_ms)
{
    cone_result_t dom;
    int32 inc_mm;
    uint8 mode  = LINK_MODE_IDLE;
    uint8 flags = 0U;
    int16 steer = 0;
    int16 speed = 0;
    uint8 guide_ok    = (uint8)((guide != 0) && (guide->valid != 0U));
    int16 tele_speed  = (uint8)(tele_valid && (tele != 0)) ? tele->speed_cmps : 0;
    uint8 stationary  = (uint8)(tele_valid && (tele != 0) && ((tele->status & LINK_ST_STATIONARY) != 0U));
    uint8 uturn_done  = (uint8)(tele_valid && (tele != 0) && ((tele->status & LINK_ST_UTURN_DONE) != 0U));
    uint8 return_done = (uint8)(tele_valid && (tele != 0) && ((tele->status & LINK_ST_RETURN_DONE) != 0U));

    if(guide_ok) { s_lost = 0U; }
    else if(s_lost < 0xFFFFU) { s_lost++; }

    cone_list_dominant(cones, &dom);   /* 最近锥桶(供返程避障/绕锥判据) */

    /* 里程增量(mm)= 速度[cm/s] × dt[ms] / 100;仅前进计。 */
    inc_mm = (tele_speed > 0) ? (((int32)tele_speed * (int32)dt_ms) / 100) : 0;

    switch(s_state)
    {
        case BRAIN_IDLE:
            /* 见到引导员即自动进入跟随(TC264 未武装则不会动)。 */
            if(guide_ok) { s_state = BRAIN_FOLLOW; s_white_hold = 0U; s_fwd_mm = 0; s_prev_offset_ok = 0u; cone_events_reset(); }
            break;

        case BRAIN_FOLLOW:
            mode = LINK_MODE_FOLLOW;
            s_fwd_mm += inc_mm;                                    /* 去程积分里程 */
            cone_events_update(cones, (uint16)(s_fwd_mm / 10));    /* 旁路记录绕锥事件序列(带里程) */
            /* 返程触发:引导员用纯白纸覆盖全画面(此时引导员被挡,guide 丢失属正常)。
             * 只在车已基本停住时才认,防行进中对着白墙/过曝误触发。 */
            if((cones != 0) && cones->white_cover && (tele_speed < BR_WHITE_MAX_SPEED))
            {
                if(s_white_hold < 0xFFFFU) { s_white_hold++; }
            }
            else { s_white_hold = 0U; }

            if(s_white_hold >= BR_WHITE_HOLD)
            {
                s_fwd_total_cm = (uint16)(s_fwd_mm / 10);   /* 锁存去程总里程 */
                s_state = BRAIN_AT_PARK; s_park_ticks = 0U;
                steer = 0; speed = 0;
                s_prev_offset_ok = 0u;
            }
            else if(guide_ok)
            {
                steer = follow_steer_centi(guide);          /* 引导员近 → follow_speed 自动降到 0 停车 */
                speed = follow_speed_cmps(guide);
                s_last_follow_steer = steer;                /* 存最近一次有效转向/速度,供短时丢失续行 */
                s_last_follow_speed = speed;
            }
            else
            {
                /* 引导员短时丢失(可能在绕桶/急弯):保持上次转向/速度朝其消失方向续行数帧;
                 * 超过容忍窗口仍未重获 → 判丢失,停车等待。s_lost 为连续丢失帧数(见 switch 前累加)。 */
                s_prev_offset_ok = 0u;  /* 重获时 D 项不跳变 */
                if(s_lost <= BR_FOLLOW_LOST_COAST)
                {
                    steer = s_last_follow_steer;
                    speed = s_last_follow_speed;
                }
                else
                {
                    steer = 0; speed = 0;   /* 确认丢失 → 停车等待 */
                }
            }
            break;

        case BRAIN_AT_PARK:
            /* 已收到白纸信号:先确保车停稳再掉头(超时兜底防 stationary 抖动)。 */
            mode = LINK_MODE_IDLE;
            s_park_ticks++;
            if(stationary || (s_park_ticks > BR_AT_PARK_TIMEOUT_TICK))
            {
                s_state = BRAIN_UTURN; s_uturn_ticks = 0U;
            }
            break;

        case BRAIN_UTURN:
            mode = LINK_MODE_UTURN;
            flags = LINK_CMDF_UTURN_TRIG;      /* TC264 本地执行掉头 */
            s_uturn_ticks++;
            if(uturn_done || (s_uturn_ticks > BR_UTURN_TIMEOUT_TICK))
            {
                s_state = BRAIN_RETURN;
                s_ret_mm = 0;                 /* 返程里程清零 */
                s_return_ticks = 0U;          /* 返程看门狗清零 */
            }
            break;

        case BRAIN_RETURN:
            mode = LINK_MODE_RETURN;
            s_return_ticks++;
            /* 返程视觉纠偏:优先按去程"事件序列"反序绕锥——把下一个锥桶保持在期望侧
             * (掉头 180° 后期望侧已镜像翻转);无序列可依据时退回原始"偏移避让"。
             * 该 steer 作为叠加量传给 TC264,与里程计回放的基准转向合成。 */
            {
                /* 返程当前位置换算到去程里程坐标:fwd_equiv = 去程总里程 - 返程已走里程。 */
                uint16 ret_cm    = (uint16)(s_ret_mm / 10);
                uint16 fwd_equiv = (s_fwd_total_cm > ret_cm) ? (uint16)(s_fwd_total_cm - ret_cm) : 0U;
                int8   expect    = cone_events_expect_side_at(fwd_equiv);   /* 按里程就近匹配(±容差),已镜像 */
                s_ret_mm += inc_mm;
                if(dom.present && (dom.area_px >= BR_CONE_NEAR_AREA))
                {
                    int32 s;
                    speed = BR_RETURN_SPEED_WEAVE;   /* 绕近处锥桶 → 降速纠偏 */
                    if(expect != 0)
                    {
                        /* 按 offset 比例把桶维持在期望侧目标偏移 desired 处:steer = KP*(desired - offset)
                         * (+ = 左);desired = expect × 目标偏移。增益/符号待实车标定。 */
                        int16 desired = (int16)((int16)expect * (int16)BR_RETURN_TARGET_OFFSET);
                        s = (int32)BR_RETURN_WEAVE_KP * ((int32)desired - (int32)dom.offset_px);
                    }
                    else
                    {
                        /* 无里程匹配:退回原始"偏移避让"(往反侧让开)。 */
                        s = (int32)BR_RETURN_AVOID_KP * (int32)dom.offset_px;
                    }
                    if(s >  BR_FOLLOW_STEER_LIM) { s =  BR_FOLLOW_STEER_LIM; }
                    if(s < -BR_FOLLOW_STEER_LIM) { s = -BR_FOLLOW_STEER_LIM; }
                    steer = (int16)s;
                }
                else
                {
                    speed = BR_RETURN_SPEED_FAST;    /* 直道无近锥 → 提速直行 */
                    steer = 0;
                }
            }
            /* 返程完成:TC264 里程计回放判定(TELE RETURN_DONE),或看门狗超时兜底。 */
            if(return_done || (s_return_ticks > BR_RETURN_TIMEOUT_TICK)) { s_state = BRAIN_AT_START; s_park_ticks = 0U; }
            break;

        case BRAIN_AT_START:
            mode = LINK_MODE_IDLE;
            s_park_ticks++;
            if(stationary || (s_park_ticks > BR_AT_START_TIMEOUT_TICK)) { s_state = BRAIN_VOICE; }
            break;

        case BRAIN_VOICE:
            /* 终态:车已停在发车区,由 TC264 既有语音链路(CI1302+TLD7002)完成灯光/鸣笛;
             * 本轮由操作员在 TC264 侧解除武装结束。此处保持停车。 */
            mode = LINK_MODE_VOICE;
            flags = LINK_CMDF_VOICE_TRIG;
            break;

        case BRAIN_DONE:
        case BRAIN_FAULT:
        default:
            mode = LINK_MODE_IDLE;
            break;
    }

    tc264_link_send_cmd(mode, flags, steer, speed);
}

brain_state_e k3c_brain_get_state(void)
{
    return s_state;
}
