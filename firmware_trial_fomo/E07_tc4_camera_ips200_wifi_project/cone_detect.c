/*
 * cone_detect.c  (见 cone_detect.h)
 *
 * 多锥桶检测:
 *   Pass 1:逐像素 RGB565→HSV,命中橙红阈值 → 累加到"所在列"统计(计数/∑y/y 上下界)。
 *   分段:  沿 x 找"活跃列"连续段(可桥接 GAP 空列)。
 *   拆分:  段过宽(长宽比提示可能粘连)时,在列直方图"谷底"处递归拆开粘连的多锥桶。
 *   收录:  每个(子)段按 面积 + 填充率 校验后,由列统计聚合成一个锥桶斑块。
 *
 * 颜色分离要点(实拍标定):室内/偏红锥桶橙簇在 H≈0..9 + 红端环绕;强光下红移到 H≈12..18
 * 且被冲淡,但亮度远高于木墙 → 双条件判据(见 is_cone_px):红橙核心(低H) 或 强光橙(H≤18 但 V 高)。
 * 木纹暖墙 H≈12..24、V~140 被 V 门槛排除;纸箱(S~70)/灰地(S~20)靠 S 排除。
 *
 * 局限:纯 x 方向 + 谷底拆分;若两桶在画面里 x 完全重叠(一前一后正对)仍会并成一个。
 *      红色塑胶跑道(国赛)与锥桶红端色相接近,需靠 V(锥桶更亮)分离——见 CONE_V_CORE,
 *      务必到现场采样后再定阈值。
 *
 * 作者:(软件手,伦敦)/ Claude Code 起草
 * 日期:2026-08-15
 * 状态:v0.3(色相分离墙体 + 谷底拆分;红跑道需现场标定 V 下限)
 */
#include "cone_detect.h"
#include "vision_detector.h"   /* vision_rgb565_to_hsv */

/* 橙红锥桶像素判据(实拍标定,双条件 OR,见 is_cone_px):
 *  A 红橙核心:H<=CONE_H_CORE 或环绕 H>=CONE_H_WRAP,且 S/V 达核心门槛
 *            (室内橙 / 偏红 / 逆光偏暗的锥桶;木纹暖墙在此色相区间极少)。
 *  B 强光橙:  H<=CONE_H_BRIGHT 且很亮(V 高)——强光下锥桶红移到 H12-18 且被冲淡,
 *            但亮度远高于木墙(V~140),用 V 门槛把两者分开。
 * ★现场光照 / 红跑道需再标定,尤其各 V 门槛★ */
#define CONE_H_CORE   (10U)     /* A:红橙核心色相上限 */
#define CONE_H_WRAP   (240U)    /* A:红端环绕下限 */
#define CONE_S_CORE   (120U)    /* A:核心饱和度下限 */
#define CONE_V_CORE   (60U)     /* A:核心明度下限(逆光更暗的锥桶;★红跑道需上调以排暗红地面★) */
#define CONE_H_BRIGHT (18U)     /* B:强光橙色相上限(含木墙区间,靠 V 分开) */
#define CONE_S_BRIGHT (100U)    /* B:强光橙饱和度下限(被冲淡,放低) */
#define CONE_V_BRIGHT (185U)    /* B:强光橙明度下限(高于木墙 V~140) */
#define CONE_MIN_AREA (40U)     /* 单簇最小像素数(滤噪) */
#define CONE_MIN_FILL_PCT (22U) /* 单簇最小填充率%(面积/包围盒):排除稀疏背景/多物拼合 */

/* 全画面白覆盖检测(返程触发:引导员出示纯白纸盖住摄像头)。 */
#define CONE_WHITE_V_MIN  (200U) /* 白:很亮 */
#define CONE_WHITE_S_MAX  (45U)  /* 白:低饱和 */
#define CONE_WHITE_PCT    (80U)  /* 全画面白占比≥此% → 判为白覆盖 */

#define CONE_MAX_W    (320U)    /* 支持到 QVGA 宽;更宽按此截断 */
#define CONE_COL_MIN  (2U)      /* 某列橙红像素 ≥ 此值才算"该列有锥桶",★标定★ */
#define CONE_COL_GAP  (3U)      /* 段内可桥接的空列数,★标定★ */
#define CONE_RAW_MAX  (12U)     /* 聚类临时上限(超出 CONE_MAX 时按面积裁剪) */

/* 长宽比谷底拆分:段过宽(w > 1.2×h)时在列数谷底拆开粘连锥桶。 */
#define CONE_SPLIT_MIN_SEG   (4U)    /* 子段最小宽度(不拆出碎条) */
#define CONE_VALLEY_FRAC_PCT (45U)   /* 谷底列数 ≤ 段峰值×此% 才算真缝隙 */
#define CONE_SPLIT_MAX_DEPTH (4U)    /* 递归拆分深度上限 */

/* 逐列统计(静态:本检测单上下文调用,免占大栈)。 */
static uint16 s_col_cnt[CONE_MAX_W];
static uint32 s_col_sy[CONE_MAX_W];
static uint16 s_col_ymin[CONE_MAX_W];
static uint16 s_col_ymax[CONE_MAX_W];

/* 单像素是否为锥桶橙红:A 红橙核心 OR B 强光橙。 */
static uint8 is_cone_px(uint8 h, uint8 s, uint8 v)
{
    if((((uint16)h <= CONE_H_CORE) || ((uint16)h >= CONE_H_WRAP)) &&
       (s >= CONE_S_CORE) && (v >= CONE_V_CORE)) { return 1u; }
    if(((uint16)h <= CONE_H_BRIGHT) && (s >= CONE_S_BRIGHT) && (v >= CONE_V_BRIGHT)) { return 1u; }
    return 0u;
}

/* 计算列区间 [a,b] 的聚合统计(仅计入有橙红像素的列)。 */
static void seg_stats(uint16 a, uint16 b, uint32 *area, uint32 *sx, uint32 *sy,
                      uint16 *ymin, uint16 *ymax)
{
    uint16 x;
    uint32 ar = 0u, sxx = 0u, syy = 0u;
    uint16 ymn = 0xFFFFu, ymx = 0u;
    for(x = a; x <= b; x++)
    {
        uint16 c = s_col_cnt[x];
        if(c == 0u) { continue; }
        ar  += c;
        sxx += (uint32)x * c;
        syy += s_col_sy[x];
        if(s_col_ymin[x] < ymn) { ymn = s_col_ymin[x]; }
        if(s_col_ymax[x] > ymx) { ymx = s_col_ymax[x]; }
    }
    *area = ar; *sx = sxx; *sy = syy;
    *ymin = (ymn == 0xFFFFu) ? 0u : ymn;
    *ymax = ymx;
}

/* 把列区间 [a,b] 作为一个锥桶收录(面积 + 填充率校验)。 */
static void emit_blob(uint16 a, uint16 b, uint16 width, cone_blob_t *raw, uint8 *nraw)
{
    uint32 area, sx, sy, bbox;
    uint16 ymin, ymax, cw, ch;
    if(*nraw >= CONE_RAW_MAX) { return; }
    seg_stats(a, b, &area, &sx, &sy, &ymin, &ymax);
    if(area < CONE_MIN_AREA) { return; }
    cw   = (uint16)(b - a + 1u);
    ch   = (uint16)(ymax - ymin + 1u);
    bbox = (uint32)cw * (uint32)ch;
    if((bbox == 0u) || ((area * 100u) < (bbox * CONE_MIN_FILL_PCT))) { return; }
    {
        int16 cx = (int16)(sx / area);
        raw[*nraw].center_x  = cx;
        raw[*nraw].center_y  = (int16)(sy / area);
        raw[*nraw].offset_px = (int16)(cx - (int16)(width / 2u));
        raw[*nraw].width_px  = cw;
        raw[*nraw].height_px = ch;
        raw[*nraw].area_px   = area;
        (*nraw)++;
    }
}

/* 段 [a,b]:过宽且存在深谷 → 谷底递归拆分;否则收录。 */
static void split_and_emit(uint16 a, uint16 b, uint16 width, uint8 depth,
                           cone_blob_t *raw, uint8 *nraw)
{
    uint32 area, sx, sy;
    uint16 ymin, ymax, cw, ch;
    if((a > b) || (*nraw >= CONE_RAW_MAX)) { return; }
    seg_stats(a, b, &area, &sx, &sy, &ymin, &ymax);
    cw = (uint16)(b - a + 1u);
    ch = (uint16)(ymax - ymin + 1u);

    /* 过宽(w > 1.2×h)、够宽可拆、未达深度上限 → 尝试谷底拆分。 */
    if((depth < CONE_SPLIT_MAX_DEPTH) &&
       (cw >= (uint16)(2u * CONE_SPLIT_MIN_SEG)) &&
       ((uint32)cw * 5u > (uint32)ch * 6u))
    {
        uint16 x, xm = a, vmin = 0xFFFFu, peak = 0u;
        for(x = a; x <= b; x++) { if(s_col_cnt[x] > peak) { peak = s_col_cnt[x]; } }
        for(x = (uint16)(a + CONE_SPLIT_MIN_SEG); (x + CONE_SPLIT_MIN_SEG) <= b; x++)
        {
            if(s_col_cnt[x] < vmin) { vmin = s_col_cnt[x]; xm = x; }
        }
        /* 谷底够深(相对峰值)→ 从 xm 拆开,谷列归入分隔,两侧各成段。 */
        if((vmin != 0xFFFFu) && (((uint32)vmin * 100u) <= ((uint32)peak * CONE_VALLEY_FRAC_PCT)))
        {
            split_and_emit(a, (uint16)(xm - 1u), width, (uint8)(depth + 1u), raw, nraw);
            split_and_emit((uint16)(xm + 1u), b, width, (uint8)(depth + 1u), raw, nraw);
            return;
        }
    }
    emit_blob(a, b, width, raw, nraw);
}

void cone_detect_process(const uint16 *rgb565, uint16 width, uint16 height, cone_list_t *list)
{
    uint16 w = (width > CONE_MAX_W) ? CONE_MAX_W : width;
    uint16 x;
    uint16 y;
    uint32 white_count = 0u;
    cone_blob_t raw[CONE_RAW_MAX];
    uint8  nraw = 0u;

    list->count = 0u;
    list->white_cover = 0u;

    /* --- Pass 1:逐像素命中橙红 → 累加到所在列的统计 --- */
    for(x = 0u; x < w; x++)
    {
        s_col_cnt[x]  = 0u;
        s_col_sy[x]   = 0u;
        s_col_ymin[x] = height;
        s_col_ymax[x] = 0u;
    }
    for(y = 0u; y < height; y++)
    {
        uint32 rowbase = (uint32)y * width;
        for(x = 0u; x < w; x++)
        {
            uint8 h;
            uint8 s;
            uint8 v;
            vision_rgb565_to_hsv(rgb565[rowbase + x], &h, &s, &v);
            if((v >= CONE_WHITE_V_MIN) && (s <= CONE_WHITE_S_MAX)) { white_count++; }
            if(is_cone_px(h, s, v))
            {
                s_col_cnt[x]++;
                s_col_sy[x] += y;
                if(y < s_col_ymin[x]) { s_col_ymin[x] = (uint16)y; }
                if(y > s_col_ymax[x]) { s_col_ymax[x] = (uint16)y; }
            }
        }
    }

    /* 全画面白覆盖(引导员出示白纸的返程触发信号)。 */
    list->white_cover = (uint8)((((uint32)white_count * 100u) >=
                                 ((uint32)w * (uint32)height * CONE_WHITE_PCT)) ? 1u : 0u);

    /* --- 找活跃列连续段(可桥接 GAP 空列),每段做谷底拆分 + 收录 --- */
    {
        uint8  in_seg = 0u;
        uint16 gap = 0u;
        uint16 x0 = 0u;
        uint16 x1 = 0u;
        for(x = 0u; x <= w; x++)   /* 多扫一列(x==w)收尾未闭合段 */
        {
            uint8 active = (uint8)((x < w) && (s_col_cnt[x] >= CONE_COL_MIN));
            if(active)
            {
                if(!in_seg) { in_seg = 1u; x0 = x; }
                gap = 0u;
                x1 = x;
            }
            else if(in_seg)
            {
                gap++;
                if((gap > CONE_COL_GAP) || (x == w))
                {
                    split_and_emit(x0, x1, width, 0u, raw, &nraw);
                    in_seg = 0u;
                    gap = 0u;
                }
            }
        }
    }

    /* --- 超过 CONE_MAX:反复去掉面积最小者,保留 x 升序 --- */
    while(nraw > CONE_MAX)
    {
        uint8 i;
        uint8 imin = 0u;
        for(i = 1u; i < nraw; i++)
        {
            if(raw[i].area_px < raw[imin].area_px) { imin = i; }
        }
        for(i = imin; i < (uint8)(nraw - 1u); i++) { raw[i] = raw[i + 1u]; }
        nraw--;
    }

    for(x = 0u; x < nraw; x++) { list->blob[x] = raw[x]; }
    list->count = nraw;
}

void cone_list_dominant(const cone_list_t *list, cone_result_t *out)
{
    uint8 i;
    uint8 ibest = 0u;

    if((list == 0) || (list->count == 0u))
    {
        out->present   = 0u;
        out->center_x  = 0;
        out->center_y  = 0;
        out->offset_px = 0;
        out->width_px  = 0u;
        out->height_px = 0u;
        out->area_px   = 0u;
        return;
    }

    for(i = 1u; i < list->count; i++)
    {
        /* 主锥桶 = 面积最大;并列取更靠下(center_y 更大 = 更近)。 */
        if((list->blob[i].area_px > list->blob[ibest].area_px) ||
           ((list->blob[i].area_px == list->blob[ibest].area_px) &&
            (list->blob[i].center_y > list->blob[ibest].center_y)))
        {
            ibest = i;
        }
    }

    out->present   = 1u;
    out->center_x  = list->blob[ibest].center_x;
    out->center_y  = list->blob[ibest].center_y;
    out->offset_px = list->blob[ibest].offset_px;
    out->width_px  = list->blob[ibest].width_px;
    out->height_px = list->blob[ibest].height_px;
    out->area_px   = list->blob[ibest].area_px;
}
