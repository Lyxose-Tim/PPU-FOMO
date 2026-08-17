/*
 * cone_events.c  (见 cone_events.h)
 *
 * 过桶状态机(去程记录用):
 *   等待:  最近锥桶面积 >= ENTER → 进入跟踪,记初始面积/所在侧/里程。
 *   跟踪:  面积创新高 → 刷新"最近时刻"的面积、所在侧、里程(此刻侧向与位置最可靠)。
 *   经过:  目标消失 或 面积回落到峰值的 <=50% → 判一次经过,追加一条事件。
 * 返程不再跑状态机:每帧用"镜像里程"就近匹配已记录事件,取其期望侧(带 ±容差)。
 *
 * 作者:(软件手,伦敦)/ Claude Code 起草
 * 日期:2026-08-15
 * 状态:v0.2
 */
#include "cone_events.h"

#define EV_ENTER_AREA    (300U)  /* 面积≥此:开始跟踪"正在接近的最近锥桶",★标定★ */
/* 经过判据用"面积回落到峰值 50%"(相对比例,自适应远近),见 dom.area*2<=peak。 */
#define EV_MATCH_TOL_PCT (10U)   /* 返程里程匹配容差:该桶去程里程的百分比,★标定★ */
#define EV_MATCH_TOL_MIN (20U)   /* 最小容差 cm(近距离兜底) */

static cone_event_t s_ev[CONE_EVENTS_MAX];
static uint8  s_count;

/* 去程过桶跟踪态 */
static uint8  s_tracking;
static uint32 s_max_area;
static int16  s_off_at_max;
static uint16 s_dist_at_max;

/* 运行过桶状态机;完成一次经过返回 1,并通过 out 带出事件(含里程)。 */
static uint8 detect_pass(const cone_list_t *cones, uint16 travel_cm, cone_event_t *out)
{
    cone_result_t dom;
    cone_list_dominant(cones, &dom);

    if(!s_tracking)
    {
        if(dom.present && (dom.area_px >= EV_ENTER_AREA))
        {
            s_tracking    = 1u;
            s_max_area    = dom.area_px;
            s_off_at_max  = dom.offset_px;
            s_dist_at_max = travel_cm;
        }
        return 0u;
    }

    /* 跟踪中:面积创新高 → 记下"最近时刻"的侧向与里程(最靠近时最可信)。 */
    if(dom.present && (dom.area_px > s_max_area))
    {
        s_max_area    = dom.area_px;
        s_off_at_max  = dom.offset_px;
        s_dist_at_max = travel_cm;
    }

    /* 经过:目标消失,或面积回落到峰值 <=50%。 */
    if((!dom.present) || (((uint32)dom.area_px * 2u) <= s_max_area))
    {
        out->side    = (s_off_at_max >= 0) ? (int8)1 : (int8)(-1);
        out->offset  = s_off_at_max;
        out->area    = (uint16)((s_max_area > 0xFFFFu) ? 0xFFFFu : s_max_area);
        out->dist_cm = s_dist_at_max;
        s_tracking = 0u;
        s_max_area = 0u;
        return 1u;
    }
    return 0u;
}

void cone_events_reset(void)
{
    s_count       = 0u;
    s_tracking    = 0u;
    s_max_area    = 0u;
    s_off_at_max  = 0;
    s_dist_at_max = 0u;
}

void cone_events_update(const cone_list_t *cones, uint16 travel_cm)
{
    cone_event_t e;
    if(detect_pass(cones, travel_cm, &e) && (s_count < CONE_EVENTS_MAX))
    {
        s_ev[s_count] = e;
        s_count++;
    }
}

uint8 cone_events_count(void) { return s_count; }

const cone_event_t *cone_events_get(uint8 i)
{
    return (i < s_count) ? &s_ev[i] : (const cone_event_t *)0;
}

int8 cone_events_expect_side_at(uint16 fwd_cm)
{
    uint8  i;
    uint8  best_i = 0xFFu;
    uint16 best_diff = 0xFFFFu;

    for(i = 0u; i < s_count; i++)
    {
        uint16 d   = (s_ev[i].dist_cm > fwd_cm) ? (uint16)(s_ev[i].dist_cm - fwd_cm)
                                                : (uint16)(fwd_cm - s_ev[i].dist_cm);
        uint16 tol = (uint16)(((uint32)s_ev[i].dist_cm * EV_MATCH_TOL_PCT) / 100u);
        if(tol < EV_MATCH_TOL_MIN) { tol = EV_MATCH_TOL_MIN; }
        if((d <= tol) && (d < best_diff)) { best_diff = d; best_i = i; }
    }

    if(best_i == 0xFFu) { return 0; }
    return (int8)(-s_ev[best_i].side);   /* 掉头 180° → 镜像翻转 */
}
