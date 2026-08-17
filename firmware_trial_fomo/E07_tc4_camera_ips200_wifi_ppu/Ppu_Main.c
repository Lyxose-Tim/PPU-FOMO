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
* 文件名称          ppu_main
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
#include <stdint.h>
#include <math.h>
#include <string.h>
#include <arc_vector.h>
#include "inter_core_comm.h"

/**  General purpose group 0 service request 0 */
#define SRC_GPSR0_SR0 /*lint --e(923, 9078)*/ (*(volatile uint32_t*)0xF4433460u)
static void TriCoreInterface_flagPpuBootedUp(void)
{
    while (SRC_GPSR0_SR0 & 0x1000000 );
	 SRC_GPSR0_SR0 |= 0x4000000; //SETR
}

static inline void init_clk(void)
{
    _sr(0xffffffff, 0x23);
}

static inline unsigned int now_clk(void)
{
	unsigned int ret = _lr(0x21);
    return ret;
}


/**
 * The graph-entry function - you can find it at the bottom of the model.c file
 * The flags: --arcppu256 --memconfig=105 -punionize
 */
extern void entry(const uint8_t *tensor_input_uint8, float  __vccm  *tensor_conv2d_17);
float __vccm model_output[MODEL_RESULT_SIZE] = {0};   /* FOMO:3×8×8=192(inter_core_comm.h) */

static volatile float time_in_ms;

unsigned int t0,t1;
 int main(void)
 {
     /* disable MPU protection of the PPU */
	 _sr(0,0x409);

     /* Notifies CPU0 that PPU is booted up */
     TriCoreInterface_flagPpuBootedUp();
     init_clk();  // clock init

	 while (1)
	 {
	     while (!shared_data->image_ready) { }   /* 等主核写好整帧(与 fomo_detect 握手) */
	     shared_data->image_ready = false;
	     t0 = now_clk();
	     entry((const uint8_t *)shared_data->image_data, (float  __vccm  *)model_output);
	     t1 = now_clk();
	     time_in_ms = ((float)(t1 - t0)) / (450000.0);
	     shared_data->model_run_time = time_in_ms;
	     memcpy(shared_data->model_results, model_output, sizeof(model_output));
	     shared_data->result_ready = true;

	 }
     return 0;
 }
