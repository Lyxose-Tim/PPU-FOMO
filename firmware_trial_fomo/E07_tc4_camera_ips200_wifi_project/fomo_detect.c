/*
 * fomo_detect.c  (见 fomo_detect.h)  —— Round3 备稿
 *
 * 流程:整帧 resize 到 128 喂共享内存 → 置 image_ready、清 result_ready → 等 PPU 出 3×8×8 网格
 * → 每格 argmax(bg/cone/other),cone 且分数够 → cone 格 → 4 邻接聚类 → 每簇一个锥桶(中心映射回原帧)。
 * 与 Ppu_Main 的"等 image_ready 再前向"握手配套。
 */
#include "fomo_detect.h"
#include "inter_core_comm.h"
#include "PpuInterface.h"

#define FG            (8)              /* 网格边 */
#define FG_CONE       (1)             /* cone 通道 */
#define FOMO_WAIT_GUARD (2000000u)    /* 等结果忙等上限,★标定★ */
#define FOMO_CONE_MARGIN (0.0f)       /* cone 分数需超过 max(bg,other) 的余量,★调大提精度★ */

void fomo_detect_init(void)
{
    PpuInterface_startPpu();
}

/* 整帧最近邻 resize 到 128×128 RGB888 CHW(screen_rgb565 已字节序校正,不再交换)。 */
static void feed_full_frame(const uint16 *frame, int W, int H)
{
    int x, y;
    shared_data->data_processing = true;
    for (y = 0; y < IMAGE_CROP_SIZE; y++)
    {
        int sy = y * H / IMAGE_CROP_SIZE;
        for (x = 0; x < IMAGE_CROP_SIZE; x++)
        {
            int sx = x * W / IMAGE_CROP_SIZE;
            uint16 px = frame[sy * W + sx];
            uint8 r5 = (px >> 11) & 0x1F, g6 = (px >> 5) & 0x3F, b5 = px & 0x1F;
            shared_data->image_data[0][y][x] = (uint8)((r5 << 3) | (r5 >> 2));
            shared_data->image_data[1][y][x] = (uint8)((g6 << 2) | (g6 >> 4));
            shared_data->image_data[2][y][x] = (uint8)((b5 << 3) | (b5 >> 2));
        }
    }
    shared_data->data_processing = false;
    shared_data->image_ready = true;
}

/* 输出布局 (1,3,8,8) 展平:idx = ch*64 + r*8 + col。 */
static float gscore(int ch, int r, int col)
{
    return shared_data->model_results[ch * (FG * FG) + r * FG + col];
}

uint8 fomo_detect(const uint16 *frame, uint16 w, uint16 h, cone_list_t *list)
{
    uint8 cone[FG][FG];
    uint8 lab[FG][FG];
    uint32 guard = 0u;
    int r, col;
    uint8 n = 0u;

    shared_data->result_ready = false;
    feed_full_frame(frame, (int)w, (int)h);
    while((!shared_data->result_ready) && (guard < FOMO_WAIT_GUARD)) { guard++; }
    list->count = 0u;                         /* 保留 white_cover 不动 */
    if(!shared_data->result_ready) { return 0u; }
    shared_data->result_ready = false;

    /* 每格 argmax → cone 二值 */
    for(r = 0; r < FG; r++)
    {
        for(col = 0; col < FG; col++)
        {
            float b = gscore(0, r, col), cs = gscore(FG_CONE, r, col), o = gscore(2, r, col);
            float other_max = (b > o) ? b : o;
            cone[r][col] = (uint8)((cs > other_max) && ((cs - other_max) >= FOMO_CONE_MARGIN));
            lab[r][col] = 0u;
        }
    }

    /* 4 邻接聚类,每簇一个锥桶 */
    for(r = 0; r < FG; r++)
    {
        for(col = 0; col < FG; col++)
        {
            int sr[FG * FG], sc[FG * FG], sp = 0;
            int sumr = 0, sumc = 0, cnt = 0, minr = r, maxr = r, minc = col, maxc = col;
            if((!cone[r][col]) || lab[r][col]) { continue; }
            sr[sp] = r; sc[sp] = col; sp++; lab[r][col] = 1u;
            while(sp > 0)
            {
                int k, cr, cc;
                const int dr[4] = { -1, 1, 0, 0 };
                const int dc[4] = { 0, 0, -1, 1 };
                sp--; cr = sr[sp]; cc = sc[sp];
                sumr += cr; sumc += cc; cnt++;
                if(cr < minr) minr = cr; if(cr > maxr) maxr = cr;
                if(cc < minc) minc = cc; if(cc > maxc) maxc = cc;
                for(k = 0; k < 4; k++)
                {
                    int nr = cr + dr[k], nc = cc + dc[k];
                    if(nr >= 0 && nr < FG && nc >= 0 && nc < FG && cone[nr][nc] && !lab[nr][nc])
                    {
                        lab[nr][nc] = 1u; sr[sp] = nr; sc[sp] = nc; sp++;
                    }
                }
            }
            if(n < CONE_MAX)
            {
                int cx = (int)((((float)sumc / cnt) + 0.5f) / FG * w);   /* 格→原帧像素 */
                int cy = (int)((((float)sumr / cnt) + 0.5f) / FG * h);
                list->blob[n].center_x  = (int16)cx;
                list->blob[n].center_y  = (int16)cy;
                list->blob[n].offset_px = (int16)(cx - (int)(w / 2u));
                list->blob[n].width_px  = (uint16)((maxc - minc + 1) * w / FG);
                list->blob[n].height_px = (uint16)((maxr - minr + 1) * h / FG);
                list->blob[n].area_px   = (uint32)(cnt * (w / FG) * (h / FG));
                n++;
            }
        }
    }
    list->count = n;
    return n;
}
