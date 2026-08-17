#ifndef TC264_LINK_H
#define TC264_LINK_H

#include "zf_common_typedef.h"
#include "vision_detector.h"

/* Set to 1U for the independent 100 ms fixed-frame UART link test. */
#define TC264_LINK_TEST_MODE        (0U)

void tc264_link_init(void);
void tc264_link_send_test_frame(void);
void tc264_link_send_target(const vision_target_t *target);
uint32 tc264_link_get_tx_count(void);

/* ===== 双向协议 v0.2（与 TC264 侧 code/link_tc4.h 逐字节一致；取代 v1 target 帧）=====
 * TC4 发 CMD(mode + 目标转向/速度)，收 TELE(位姿 + 状态)。 */
#define LINK_V2_VERSION      (0x02U)
#define LINK_V2_TYPE_CMD     (0x01U)
#define LINK_V2_TYPE_TELE    (0x02U)
#define LINK_V2_CMD_LEN      (12U)
#define LINK_V2_TELE_LEN     (11U)
/* CMD.mode */
#define LINK_MODE_IDLE   (0U)
#define LINK_MODE_FOLLOW (1U)
#define LINK_MODE_UTURN  (2U)
#define LINK_MODE_RETURN (3U)
#define LINK_MODE_VOICE  (4U)
#define LINK_MODE_STOP   (5U)
/* CMD.flags */
#define LINK_CMDF_UTURN_TRIG (1U << 0)
#define LINK_CMDF_ESTOP_REQ  (1U << 1)
#define LINK_CMDF_VOICE_TRIG (1U << 2)
/* TELE.status */
#define LINK_ST_STATIONARY  (1U << 0)
#define LINK_ST_ESTOP       (1U << 1)
#define LINK_ST_STEER_FAULT (1U << 2)
#define LINK_ST_UTURN_DONE  (1U << 3)
#define LINK_ST_RC_ACTIVE   (1U << 4)
#define LINK_ST_READY       (1U << 5)
#define LINK_ST_RETURN_DONE (1U << 6)

typedef struct
{
    int16 yaw_dcdeg;   /* 偏航 0.1° */
    int16 speed_cmps;
    uint8 status;
    uint8 seq;
} link_tele_t;

/* TC4 → TC264：发指令。 */
void  tc264_link_send_cmd(uint8 mode, uint8 flags, int16 target_steer, int16 target_speed);
/* UART_4 RX 中断里逐字节喂；解析 TC264 的 TELE。 */
void  tc264_link_feed_byte(uint8 b);
/* 取最新一条新到的 TELE；有返回 1 并写 out。 */
uint8 tc264_link_poll_tele(link_tele_t *out);

#endif
