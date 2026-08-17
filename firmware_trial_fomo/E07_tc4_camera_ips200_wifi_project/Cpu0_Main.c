/*********************************************************************************************************************
* TC4D7 Opensourec Library 即（TC4D7 开源库）是一个基于官方 SDK 接口的第三方开源库
* Copyright (c) 2026 SEEKFREE 逐飞科技
*
* 本文件是 TC4D7 开源库的一部分
*
* TC4D7 开源库 是免费软件
* 您可以根据自由软件基金会发布的 GPL（GNU General Public License，即 GNU通用公共许可证）的条款
* 即 GPL 的第3版（即 GPL3.0）或（您选择的）任何后来的版本，重新发布和/或修改它
*
* 本开源库的发布是希望它能发挥作用，但并未对其作任何的保证
* 甚至没有隐含的适销性或适合特定用途的保证
* 更多细节请参见 GPL
*
* 您应该在收到本开源库的同时收到一份 GPL 的副本
* 如果没有，请参阅<https://www.gnu.org/licenses/>
*
* 额外注明：
* 本开源库使用 GPL3.0 开源许可证协议 以上许可申明为译文版本
* 许可申明英文版在 zf_libraries/doc 文件夹下的 GPL3_permission_statement.txt 文件中
* 许可证副本在 zf_libraries 文件夹下 即该文件夹下的 LICENSE 文件
* 欢迎各位使用并传播本程序 但修改内容时必须保留逐飞科技的版权声明（即本声明）
*
* 文件名称          cpu0_main.c
* 公司名称          成都逐飞科技有限公司
* 版本信息          查看 libraries/doc 文件夹内 version 文件 版本说明
* 开发环境          ACS v1.0.22
* 适用平台          TC4D7
* 店铺链接          https://seekfree.taobao.com/
*
* 修改记录
* 日期              作者                备注
* 2026-07-15       shangyu            first version
********************************************************************************************************************/
#include "zf_common_headfile.h"
#include "IfxStm.h"
#include "vision_detector.h"
#include "tc264_link.h"
#include "k3c_brain.h"
#include "cone_detect.h"
#include "fomo_detect.h"
#include "wifi_core1_shared.h"

// *************************** 例程测试说明 ***************************
// 1.摄像头接在模块的摄像头接口 注意线序，2寸IPS模块插入模块屏幕接口
// 2.模块烧录完成本例程
// 3.模块上电，下载器可能供电不足，需要使用额外的typec接口或者串口的5V供电
// 4.电脑开启热点 lyxose，并在逐飞助手 V2 中开启 8086 端口 TCP Server
// 5.屏幕显示带检测框的摄像头图像，逐飞助手同步显示相同的 RGB565 图像
// 如果发现现象与说明严重不符 请参照本文件最下方 例程常见问题说明 进行排查
// **************************** 代码区域 ****************************

static vision_target_t vision_target;
static link_tele_t brain_tele;
static uint8 brain_tele_valid = 0U;
static cone_list_t   cone_list;
static uint16 vision_frame_id = 0U;
static uint16 camera_fps = 0U;
static uint16 capture_fps = 0U;
static uint16 screen_fps = 0U;
static uint16 wifi_fps = 0U;
static uint16 detector_ms = 0U;
static uint16 transfer_ms = 0U;
static uint32 screen_frame_count = 0U;
static uint32 fps_vsync_count_start = 0U;
static uint32 fps_capture_count_start = 0U;
static uint32 fps_screen_count_start = 0U;
static uint32 fps_wifi_count_start = 0U;
static uint64 fps_window_start = 0U;
static uint8 status_refresh_divider = 0U;
static uint16 screen_rgb565[SCC8660_W * SCC8660_H];
static uint8 detector_hsv_score[SCC8660_W * SCC8660_H];

#if defined(__GNUC__)
#define VISION_HOT __attribute__((optimize("O2")))
#else
#define VISION_HOT
#endif

volatile wifi_core1_shared_t wifi_core1_shared
    __attribute__((section(".sharedvar"), aligned(4)));

static void vision_wifi_publish_frame(void)
{
    if(wifi_core1_shared.state != WIFI_CORE1_CONNECTED) return;

    if(wifi_core1_shared.frame_ready)
    {
        wifi_core1_shared.dropped_frames++;
        return;
    }

    memcpy((void *)wifi_core1_shared.frame_rgb565,
           screen_rgb565,
           sizeof(screen_rgb565));
    __dsync();
    wifi_core1_shared.frame_ready = 1U;
}

/*
 * Convert the complete camera frame first, then send it as one uninterrupted
 * QSPI stream.  The library's scaled-image helper sends one stream per row;
 * eliminating those 120 stream endings shortens the LCD update and prevents
 * visible discontinuities between rows.
 */
static void vision_buffer_draw_hline(uint16 x1, uint16 x2, uint16 y, uint16 color)
{
    uint16 x;
    if((y >= SCC8660_H) || (x1 >= SCC8660_W)) return;
    if(x2 >= SCC8660_W) x2 = SCC8660_W - 1U;
    for(x = x1; x <= x2; x++) screen_rgb565[(uint32)y * SCC8660_W + x] = color;
}

static void vision_buffer_draw_vline(uint16 x, uint16 y1, uint16 y2, uint16 color)
{
    uint16 y;
    if((x >= SCC8660_W) || (y1 >= SCC8660_H)) return;
    if(y2 >= SCC8660_H) y2 = SCC8660_H - 1U;
    for(y = y1; y <= y2; y++) screen_rgb565[(uint32)y * SCC8660_W + x] = color;
}

static void vision_render_target(const vision_target_t *target)
{
    if(target->valid)
    {
        uint16 left = (uint16)(target->center_x - (int16)(target->width_px / 2U));
        uint16 top = (uint16)(target->center_y - (int16)(target->height_px / 2U));
        uint16 right = (uint16)(left + target->width_px - 1U);
        uint16 bottom = (uint16)(top + target->height_px - 1U);
        uint16 center_x = (uint16)target->center_x;
        uint16 center_y = (uint16)target->center_y;
        uint16 cross_left = (center_x > 3U) ? center_x - 3U : 0U;
        uint16 cross_top = (center_y > 3U) ? center_y - 3U : 0U;

        vision_buffer_draw_hline(left, right, top, RGB565_RED);
        vision_buffer_draw_hline(left, right, bottom, RGB565_RED);
        vision_buffer_draw_vline(left, top, bottom, RGB565_RED);
        vision_buffer_draw_vline(right, top, bottom, RGB565_RED);
        vision_buffer_draw_hline(cross_left, center_x + 3U, center_y, RGB565_GREEN);
        vision_buffer_draw_vline(center_x, cross_top, center_y + 3U, RGB565_GREEN);
    }
}

/* 把检测到的锥桶画到取景缓冲:蓝框 + 黄十字(区别于引导员的红框绿十字)。 */
static void vision_render_cones(const cone_list_t *cones)
{
    uint8 i;
    for(i = 0U; i < cones->count; i++)
    {
        const cone_blob_t *c = &cones->blob[i];
        int16 l = (int16)(c->center_x - (int16)(c->width_px / 2U));
        int16 t = (int16)(c->center_y - (int16)(c->height_px / 2U));
        int16 r = (int16)(l + (int16)c->width_px - 1);
        int16 b = (int16)(t + (int16)c->height_px - 1);
        uint16 cx = (uint16)c->center_x;
        uint16 cy = (uint16)c->center_y;
        uint16 clx = (cx > 3U) ? (uint16)(cx - 3U) : 0U;
        uint16 cty = (cy > 3U) ? (uint16)(cy - 3U) : 0U;
        if(l < 0) { l = 0; }
        if(t < 0) { t = 0; }
        if(r < 0) { r = 0; }
        if(b < 0) { b = 0; }
        vision_buffer_draw_hline((uint16)l, (uint16)r, (uint16)t, RGB565_BLUE);
        vision_buffer_draw_hline((uint16)l, (uint16)r, (uint16)b, RGB565_BLUE);
        vision_buffer_draw_vline((uint16)l, (uint16)t, (uint16)b, RGB565_BLUE);
        vision_buffer_draw_vline((uint16)r, (uint16)t, (uint16)b, RGB565_BLUE);
        vision_buffer_draw_hline(clx, (uint16)(cx + 3U), cy, RGB565_YELLOW);
        vision_buffer_draw_vline(cx, cty, (uint16)(cy + 3U), RGB565_YELLOW);
    }
}

static void VISION_HOT vision_prepare_frame(const uint16 *image)
{
    uint32 i;

    for(i = 0U; i < (SCC8660_W * SCC8660_H); i++)
    {
        /* SCC8660 sends RGB565 high byte first; DMA stores those bytes in little-endian RAM. */
        uint16 raw = image[i];
        uint16 pixel = (uint16)((raw << 8U) | (raw >> 8U));
        screen_rgb565[i] = pixel;
    }
}

static void VISION_HOT vision_display_frame(void)
{
    IPS200_CS(0);
    ips200_set_region(0U, 0U, SCC8660_W - 1U, SCC8660_H - 1U);
    ips200_write_16bit_data_array(screen_rgb565, SCC8660_W * SCC8660_H);
    IPS200_CS(1);
}

static void vision_update_fps(void)
{
    uint64 now = IfxStm_get(&MODULE_CPU0);
    uint64 elapsed;
    uint64 one_second = IfxStm_getTicksFromMilliseconds(1000U);

    if(fps_window_start == 0U)
    {
        fps_window_start = now;
        fps_vsync_count_start = scc8660_vsync_count;
        fps_capture_count_start = scc8660_capture_count;
        fps_screen_count_start = screen_frame_count;
        fps_wifi_count_start = wifi_core1_shared.sent_frames;
        return;
    }

    elapsed = now - fps_window_start;
    if(elapsed >= one_second)
    {
        uint32 camera_frames = scc8660_vsync_count - fps_vsync_count_start;
        uint32 capture_frames = scc8660_capture_count - fps_capture_count_start;
        uint32 screen_frames = screen_frame_count - fps_screen_count_start;
        uint32 wifi_frames = wifi_core1_shared.sent_frames - fps_wifi_count_start;

        camera_fps = (uint16)(((uint64)camera_frames * one_second + elapsed / 2U) / elapsed);
        capture_fps = (uint16)(((uint64)capture_frames * one_second + elapsed / 2U) / elapsed);
        screen_fps = (uint16)(((uint64)screen_frames * one_second + elapsed / 2U) / elapsed);
        wifi_fps = (uint16)(((uint64)wifi_frames * one_second + elapsed / 2U) / elapsed);
        fps_window_start = now;
        fps_vsync_count_start = scc8660_vsync_count;
        fps_capture_count_start = scc8660_capture_count;
        fps_screen_count_start = screen_frame_count;
        fps_wifi_count_start = wifi_core1_shared.sent_frames;
    }
}

static void vision_draw_target(const vision_target_t *target)
{
    status_refresh_divider++;
    if(status_refresh_divider >= 5U)
    {
        status_refresh_divider = 0U;
        if(target->valid)
            ips200_show_string(164, 0, target->local_search ? "validL" : "validF");
        else
            ips200_show_string(164, 0, "lost  ");
        ips200_show_string(164, 16, "conf:");
        ips200_show_uint(204, 16, target->confidence, 3);
        ips200_show_string(164, 32, "x:");
        ips200_show_int(180, 32, target->center_x, 3);
        ips200_show_string(164, 48, "y:");
        ips200_show_int(180, 48, target->center_y, 3);
        ips200_show_string(164, 64, "cam:");
        ips200_show_uint(196, 64, camera_fps, 3);
        ips200_show_string(164, 80, "lcd:");
        ips200_show_uint(196, 80, screen_fps, 3);
        ips200_show_string(164, 96, "dma:");
        ips200_show_uint(196, 96, scc8660_dma_request_lost_count, 5);
        ips200_show_string(164, 112, "det:");
        ips200_show_uint(196, 112, detector_ms, 3);
        ips200_show_string(164, 128, "tx:");
        ips200_show_uint(188, 128, transfer_ms, 3);
        ips200_show_string(164, 144, "cap:");
        ips200_show_uint(196, 144, capture_fps, 3);
        ips200_show_string(164, 160, "net:");
        ips200_show_uint(196, 160, wifi_fps, 3);
        ips200_show_string(164, 176, "wtx:");
        ips200_show_uint(196, 176, wifi_core1_shared.last_send_ms, 3);
        ips200_show_string(164, 192, "s:");
        ips200_show_uint(180, 192, target->debug_stage, 1);
        ips200_show_string(188, 192, "p:");
        ips200_show_uint(204, 192, target->peak_cyan_score, 3);

        if(!target->valid)
        {
            ips200_show_string(164, 208, "dir:lost ");
            ips200_show_string(164, 224, "off:----");
        }
        else
        {
            uint16 offset_abs = (target->offset_px < 0) ?
                                (uint16)(-target->offset_px) :
                                (uint16)target->offset_px;

            if(target->turn == VISION_TURN_LEFT)
            {
                ips200_show_string(164, 208, "dir:left ");
            }
            else if(target->turn == VISION_TURN_RIGHT)
            {
                ips200_show_string(164, 208, "dir:right");
            }
            else
            {
                ips200_show_string(164, 208, "dir:mid  ");
            }

            ips200_show_string(164, 224, "off:");
            ips200_show_string(196, 224, (target->offset_px < 0) ? "-" : "+");
            ips200_show_uint(204, 224, offset_abs, 3);
        }

        /* 图像下方空白区:锥桶数 / 白覆盖 / 状态机相位(调试标定用)。 */
        ips200_show_string(0, 124, "cn:");
        ips200_show_uint(24, 124, (uint32)cone_list.count, 1);
        ips200_show_string(40, 124, "WHT:");
        ips200_show_uint(72, 124, (uint32)cone_list.white_cover, 1);
        ips200_show_string(88, 124, "st:");
        ips200_show_uint(112, 124, (uint32)k3c_brain_get_state(), 1);
    }
}

void core0_main(void)
{
    allowAccess();
    clock_init();
    debug_init();
    tc264_link_init();
    k3c_brain_init();

#if TC264_LINK_TEST_MODE
    while(1)
    {
        tc264_link_send_test_frame();
        system_delay_ms(100U);
    }
#else
    ips200_init(IPS200_TYPE_SPI);
    memset((void *)&wifi_core1_shared, 0, sizeof(wifi_core1_shared));
    __dsync();
    wifi_core1_shared.start_magic = WIFI_CORE1_START_MAGIC;
    ips200_show_string(0, 0, "wifi on cpu1...");

    ips200_show_string(0, 64, "scc8660 init.");
    while(1)
    {
        if(scc8660_init())
            ips200_show_string(0, 80, "scc8660 reinit.");
        else
            break;
        system_delay_ms(500);                                                   // 短延时快速闪灯表示异常
    }
    ips200_show_string(0, 16, "init success.");

    fomo_detect_init();   /* 启动 PPU(FOMO 网格检测) */

    while (1)
    {
        if(scc8660_finish_flag)
        {
            uint8 ready_index = scc8660_ready_index;
            uint16 *frame = (uint16 *)scc8660_image[ready_index][0];
            uint64 stage_start = IfxStm_get(&MODULE_CPU0);
            uint64 stage_end;
            uint64 ticks_per_ms = IfxStm_getTicksFromMilliseconds(1U);
            static uint64 last_frame_stm = 0U;
            uint16 frame_ms = 0U;
            if(last_frame_stm != 0U)
            {
                uint16 fm = (uint16)((stage_start - last_frame_stm) / ticks_per_ms);
                frame_ms = (fm > 200U) ? 0U : fm;   /* 异常间隔(首帧/暂停)→ 本帧不积分里程 */
            }
            last_frame_stm = stage_start;

            vision_prepare_frame(frame);
            vision_detector_process_rgb565(screen_rgb565,
                                           SCC8660_W,
                                           SCC8660_H,
                                           SCC8660_W,
                                           vision_frame_id++,
                                           detector_hsv_score,
                                           &vision_target);
            /* 收 TC264 遥测 + 跑主状态机 + 发 CMD(取代旧的 send_target)。 */
            cone_detect_process(screen_rgb565, SCC8660_W, SCC8660_H, &cone_list);   /* 仅取 white_cover(白纸信号) */
            fomo_detect(screen_rgb565, SCC8660_W, SCC8660_H, &cone_list);           /* FOMO 网格解码 → 锥桶坐标(保留 white_cover) */
            if(tc264_link_poll_tele(&brain_tele)) { brain_tele_valid = 1U; }
            k3c_brain_update(&vision_target, &cone_list, &brain_tele, brain_tele_valid, frame_ms);
            stage_end = IfxStm_get(&MODULE_CPU0);
            detector_ms = (uint16)((stage_end - stage_start + ticks_per_ms / 2U) / ticks_per_ms);
            stage_start = stage_end;
            vision_render_target(&vision_target);
            vision_render_cones(&cone_list);   /* 蓝框+黄十字标出识别到的锥桶 */
            vision_display_frame();
            stage_end = IfxStm_get(&MODULE_CPU0);
            transfer_ms = (uint16)((stage_end - stage_start + ticks_per_ms / 2U) / ticks_per_ms);
            screen_frame_count++;

            /* Copy only into the non-cached LMU mailbox; CPU1 owns it while ready is set. */
            vision_wifi_publish_frame();

            vision_update_fps();
            vision_draw_target(&vision_target);
            scc8660_finish_flag = 0;       // 检测、显示和发送结束，释放 CPU 当前读取的双缓冲帧
        }
    }
#endif
}
// **************************** 代码区域 ****************************
// *************************** 例程常见问题说明 ***************************
// 遇到问题时请按照以下问题检查列表检查
// 问题1：屏幕不显示
//      如果使用模块测试
//      检查屏幕是不是插错位置了 检查引脚对应关系
//      如果对应引脚都正确 检查一下是否有引脚波形不对 需要有示波器
//      无法完成波形测试则复制一个GPIO例程将屏幕所有IO初始化为GPIO翻转电平 看看是否受控
// 问题2：显示 reinit 字样
//      检查接线是否正常
//      模块供电是否使用5V供电
// 问题2：显示图像杂乱 错位
//      检查摄像头信号线是否有松动
