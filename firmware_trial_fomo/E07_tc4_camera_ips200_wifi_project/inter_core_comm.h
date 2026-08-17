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
* 文件名称          inter_core_comm.h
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
#ifndef INTER_CORE_COMM_H
#define INTER_CORE_COMM_H

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

// 图像尺寸定义
#define SCC8660_W               (160)
#define SCC8660_H               (120)
#define IMAGE_CROP_SIZE         (128)           // 截取128x128

// 共享内存基地址
#define SHARED_MEM_BASE         (0xB0000000)

// 模型结果数组大小(FOMO:3类 × 8×8 网格 = 192,布局 ch*64+r*8+col)
#define MODEL_RESULT_SIZE       (192)

// 共享内存结构体定义
typedef struct {
    // RGB888图像数据 - 通道分离格式 [通道][行][列]
    uint8_t image_data[3][IMAGE_CROP_SIZE][IMAGE_CROP_SIZE];

    // 模型推理结果数组 (1x6)
    float model_results[MODEL_RESULT_SIZE];

    float model_run_time;

    // 状态标志位
    volatile bool image_ready;      // 图像传输完成标志
    volatile bool result_ready;     // 模型结果输出完成标志

    // 可选：添加同步保护标志
    volatile bool data_processing;  // 数据处理中标志
} SharedData_t;

// 共享内存指针（指向0xB0000000）
static volatile SharedData_t *shared_data = (volatile SharedData_t *)SHARED_MEM_BASE;

/**
 * @brief 从160x128图像中截取中间的128x128区域并转换为RGB888格式
 * @param image_copy 原始RGB565图像数据 (160x128)
 *
 * 转换说明：
 * - 从160x128图像中截取中间的128x128区域
 * - 水平方向: 从像素16开始截取128个像素 (160-128)/2 = 16
 * - 垂直方向: 全部保留 (128x128)
 * - RGB565 -> RGB888 转换
 * - 存储格式: image_data[通道][行][列]
 */
static inline void crop_and_convert_to_rgb888(uint16_t image_copy[SCC8660_H][SCC8660_W])
{
    const int crop_start_x = (SCC8660_W - IMAGE_CROP_SIZE) / 2;  // 16
    const int crop_size = IMAGE_CROP_SIZE;

    // 设置处理中标志
    shared_data->data_processing = true;

    // 遍历128x128区域，按通道分离存储
    for (int y = 0; y < crop_size; y++) {
        for (int x = 0; x < crop_size; x++) {
            // 获取RGB565像素值 (从截取区域)
            uint16_t rgb565 = ((((uint16_t)(image_copy[y][crop_start_x + x]) << 8)&0xFF00) | ((uint16_t)(image_copy[y][crop_start_x + x]) >> 8));

            // RGB565转RGB888
            // 提取RGB分量 (5-6-5格式)
            uint8_t r5 = (rgb565 >> 11) & 0x1F;    // 5位红色
            uint8_t g6 = (rgb565 >> 5) & 0x3F;     // 6位绿色
            uint8_t b5 = rgb565 & 0x1F;            // 5位蓝色

            // 扩展为8位 (使用移位和或运算进行近似)
            uint8_t r8 = (r5 << 3) | (r5 >> 2);     // 5位->8位
            uint8_t g8 = (g6 << 2) | (g6 >> 4);     // 6位->8位
            uint8_t b8 = (b5 << 3) | (b5 >> 2);     // 5位->8位

            // 按通道分离存储: [通道][行][列]
            shared_data->image_data[0][y][x] = r8;  // R通道
            shared_data->image_data[1][y][x] = g8;  // G通道
            shared_data->image_data[2][y][x] = b8;  // B通道
        }
    }

    // 设置图像就绪标志
    shared_data->image_ready = true;

    // 清除处理中标志
    shared_data->data_processing = false;
}

#endif // INTER_CORE_COMM_H
