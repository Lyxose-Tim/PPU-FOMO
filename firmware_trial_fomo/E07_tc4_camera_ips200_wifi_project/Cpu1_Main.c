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
* 文件名称          cpu1_main.c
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
#include "wifi_core1_config.h"
#include "wifi_core1_shared.h"

static uint8 camera_data_head[] =
{
    0xAA, 0x00, 0x02, 0x03,
    (WIFI_FRAME_WIDTH & 0xFF), (WIFI_FRAME_WIDTH >> 8),
    (WIFI_FRAME_HEIGHT & 0xFF), (WIFI_FRAME_HEIGHT >> 8),
    0x01, 0x00, 0x00, 0x00
};

static void wifi_core1_header_init(void)
{
    uint8 sum = 0U;
    uint32 i;

    for(i = 0U; i < sizeof(camera_data_head); i++)
    {
        if(i != 1U) sum = (uint8)(sum + camera_data_head[i]);
    }
    camera_data_head[1] = sum;
}

static uint8 wifi_core1_send_all(const uint8 *data, uint32 length)
{
    uint32 remaining = length;
    uint8 no_progress_count = 0U;

    while(remaining > 0U)
    {
        uint32 previous_remaining = remaining;
        const uint8 *next_data = data + (length - remaining);

        remaining = wifi_spi_send_buffer(next_data, remaining);
        if(remaining == 0U) return 1U;

        if(remaining >= previous_remaining)
        {
            no_progress_count++;
            if(no_progress_count >= WIFI_CORE1_NO_PROGRESS_RETRIES) return 0U;
            system_delay_ms(WIFI_CORE1_RETRY_DELAY_MS);
        }
        else
        {
            no_progress_count = 0U;
        }
    }

    return 1U;
}

static uint8 wifi_core1_send_frame(const uint16 *frame)
{
    if(!wifi_core1_send_all(camera_data_head, sizeof(camera_data_head))) return 0U;
    return wifi_core1_send_all((const uint8 *)frame,
                               WIFI_FRAME_PIXELS * sizeof(uint16));
}

void core1_main(void)
{
    IfxCpu_enableInterrupts();
    
    /* !!WATCHDOG1 IS DISABLED HERE!!
     * Enable the watchdog and service it periodically if it is required
     */
    IfxWtu_disableCpuWatchdog(IfxWtu_getCpuWatchdogPassword());

    /* CPU0 clears the shared mailbox before publishing this exact start token. */
    while(wifi_core1_shared.start_magic != WIFI_CORE1_START_MAGIC)
    {
    }

    wifi_core1_shared.state = WIFI_CORE1_INITIALIZING;
    wifi_core1_header_init();
    if(wifi_spi_init(WIFI_CORE1_SSID, WIFI_CORE1_PASSWORD))
    {
        wifi_core1_shared.state = WIFI_CORE1_WIFI_ERROR;
    }
    else if((1 != WIFI_SPI_AUTO_CONNECT) &&
            wifi_spi_socket_connect(WIFI_CORE1_TRANSPORT,
                                    WIFI_CORE1_TARGET_IP,
                                    WIFI_CORE1_TARGET_PORT,
                                    WIFI_CORE1_LOCAL_PORT))
    {
        wifi_core1_shared.state = WIFI_CORE1_SOCKET_ERROR;
    }
    else
    {
        wifi_core1_shared.state = WIFI_CORE1_CONNECTED;
    }

    while(1)
    {
        if((wifi_core1_shared.state == WIFI_CORE1_CONNECTED) &&
           wifi_core1_shared.frame_ready)
        {
            uint64 start;
            uint64 end;
            uint64 ticks_per_ms = IfxStm_getTicksFromMilliseconds(1U);

            __dsync();
            start = IfxStm_get(&MODULE_CPU1);
            if(wifi_core1_send_frame((const uint16 *)wifi_core1_shared.frame_rgb565))
                wifi_core1_shared.sent_frames++;
            else
            {
                wifi_core1_shared.send_errors++;
            }
            end = IfxStm_get(&MODULE_CPU1);
            wifi_core1_shared.last_send_ms =
                (uint16)((end - start + ticks_per_ms / 2U) / ticks_per_ms);
            __dsync();
            wifi_core1_shared.frame_ready = 0U;
            system_delay_ms(WIFI_CORE1_FRAME_GAP_MS);
        }
    }
}
