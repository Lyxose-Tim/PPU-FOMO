#include "tc264_link.h"
#include "zf_driver_uart.h"

#define TC264_LINK_UART_INDEX       (UART_4)
#define TC264_LINK_UART_BAUD        (115200U)
#define TC264_LINK_UART_TX_PIN      (UART4_TX_P00_9)
#define TC264_LINK_UART_RX_PIN      (UART4_RX_P00_12)

#define TC264_LINK_FRAME_SIZE       (12U)
#define TC264_LINK_HEAD0            (0xA5U)
#define TC264_LINK_HEAD1            (0x5AU)
#define TC264_LINK_VERSION          (0x01U)
#define TC264_LINK_VALID_FLAG       (0x01U)
#define TC264_LINK_CRC8_POLY        (0x07U)

static uint32 tc264_link_tx_count = 0U;

static const uint8 tc264_link_test_frame[TC264_LINK_FRAME_SIZE] =
{
    0xA5U, 0x5AU, 0x01U, 0x01U,
    0x34U, 0x12U, 0xF6U, 0xFFU,
    0x64U, 0x20U, 0x01U, 0x9FU
};

static uint8 tc264_link_crc8(const uint8 *data, uint32 length)
{
    uint8 crc = 0U;
    uint32 byte_index;

    for(byte_index = 0U; byte_index < length; byte_index++)
    {
        uint8 bit_index;

        crc ^= data[byte_index];
        for(bit_index = 0U; bit_index < 8U; bit_index++)
        {
            if((crc & 0x80U) != 0U)
            {
                crc = (uint8)((crc << 1U) ^ TC264_LINK_CRC8_POLY);
            }
            else
            {
                crc = (uint8)(crc << 1U);
            }
        }
    }

    return crc;
}

void tc264_link_init(void)
{
    uart_init(TC264_LINK_UART_INDEX,
              TC264_LINK_UART_BAUD,
              TC264_LINK_UART_TX_PIN,
              TC264_LINK_UART_RX_PIN);
    uart_rx_interrupt(TC264_LINK_UART_INDEX, 1);   /* 双向:开 RX 收 TC264 的 TELE */
}

void tc264_link_send_test_frame(void)
{
    uart_write_buffer(TC264_LINK_UART_INDEX,
                      tc264_link_test_frame,
                      TC264_LINK_FRAME_SIZE);
    tc264_link_tx_count++;
}

void tc264_link_send_target(const vision_target_t *target)
{
    uint8 frame[TC264_LINK_FRAME_SIZE];
    uint16 frame_id;
    uint16 offset_raw = 0U;

    if(target == 0)
    {
        return;
    }

    frame_id = target->frame_id;
    frame[0] = TC264_LINK_HEAD0;
    frame[1] = TC264_LINK_HEAD1;
    frame[2] = TC264_LINK_VERSION;
    frame[3] = target->valid ? TC264_LINK_VALID_FLAG : 0U;
    frame[4] = (uint8)(frame_id & 0xFFU);
    frame[5] = (uint8)((frame_id >> 8U) & 0xFFU);

    if(target->valid)
    {
        offset_raw = (uint16)target->offset_px;
        frame[8] = (target->confidence > 100U) ? 100U : target->confidence;
        frame[9] = (target->width_px > 255U) ? 255U : (uint8)target->width_px;
        frame[10] = (uint8)target->turn;
    }
    else
    {
        frame[8] = 0U;
        frame[9] = 0U;
        frame[10] = 0U;
    }

    frame[6] = (uint8)(offset_raw & 0xFFU);
    frame[7] = (uint8)((offset_raw >> 8U) & 0xFFU);
    frame[11] = tc264_link_crc8(frame, TC264_LINK_FRAME_SIZE - 1U);

    uart_write_buffer(TC264_LINK_UART_INDEX, frame, TC264_LINK_FRAME_SIZE);
    tc264_link_tx_count++;
}

uint32 tc264_link_get_tx_count(void)
{
    return tc264_link_tx_count;
}

/* ===== 双向协议 v0.2：发 CMD / 收 TELE ===== */
static uint8 s_cmd_seq = 0U;

#define TELE_RX_WAIT_H0 (0U)
#define TELE_RX_WAIT_H1 (1U)
#define TELE_RX_BODY    (2U)
static uint8  s_tele_state = TELE_RX_WAIT_H0;
static uint8  s_tele_buf[LINK_V2_TELE_LEN];
static uint16 s_tele_len = 0U;
static link_tele_t     s_tele[2];
static volatile uint8  s_tele_pub = 0U;
static volatile uint8  s_tele_new = 0U;

static int16 tele_le_i16(const uint8 *p)
{
    return (int16)((uint16)p[0] | (uint16)((uint16)p[1] << 8));
}

void tc264_link_send_cmd(uint8 mode, uint8 flags, int16 target_steer, int16 target_speed)
{
    uint8 f[LINK_V2_CMD_LEN];
    f[0]  = TC264_LINK_HEAD0;
    f[1]  = TC264_LINK_HEAD1;
    f[2]  = LINK_V2_VERSION;
    f[3]  = LINK_V2_TYPE_CMD;
    f[4]  = mode;
    f[5]  = flags;
    f[6]  = (uint8)((uint16)target_steer & 0xFFU);
    f[7]  = (uint8)(((uint16)target_steer >> 8) & 0xFFU);
    f[8]  = (uint8)((uint16)target_speed & 0xFFU);
    f[9]  = (uint8)(((uint16)target_speed >> 8) & 0xFFU);
    f[10] = s_cmd_seq++;
    f[11] = tc264_link_crc8(f, LINK_V2_CMD_LEN - 1U);
    uart_write_buffer(TC264_LINK_UART_INDEX, f, LINK_V2_CMD_LEN);
    tc264_link_tx_count++;
}

void tc264_link_feed_byte(uint8 b)
{
    switch(s_tele_state)
    {
        case TELE_RX_WAIT_H0:
            if(b == TC264_LINK_HEAD0) { s_tele_buf[0] = b; s_tele_state = TELE_RX_WAIT_H1; }
            break;

        case TELE_RX_WAIT_H1:
            if(b == TC264_LINK_HEAD1) { s_tele_buf[1] = b; s_tele_len = 2U; s_tele_state = TELE_RX_BODY; }
            else { s_tele_state = (b == TC264_LINK_HEAD0) ? TELE_RX_WAIT_H1 : TELE_RX_WAIT_H0; }
            break;

        case TELE_RX_BODY:
        default:
            s_tele_buf[s_tele_len] = b;
            s_tele_len = (uint16)(s_tele_len + 1U);
            if(s_tele_len >= LINK_V2_TELE_LEN)
            {
                uint8 ok = (s_tele_buf[2] == LINK_V2_VERSION) && (s_tele_buf[3] == LINK_V2_TYPE_TELE);
                if(ok && (tc264_link_crc8(s_tele_buf, LINK_V2_TELE_LEN - 1U) == s_tele_buf[LINK_V2_TELE_LEN - 1U]))
                {
                    uint8 w = (uint8)(1U - s_tele_pub);
                    s_tele[w].yaw_dcdeg  = tele_le_i16(&s_tele_buf[4]);
                    s_tele[w].speed_cmps = tele_le_i16(&s_tele_buf[6]);
                    s_tele[w].status     = s_tele_buf[8];
                    s_tele[w].seq        = s_tele_buf[9];
                    s_tele_pub = w;
                    s_tele_new = 1U;
                }
                s_tele_state = TELE_RX_WAIT_H0;
                s_tele_len = 0U;
            }
            break;
    }
}

uint8 tc264_link_poll_tele(link_tele_t *out)
{
    if(!s_tele_new) { return 0U; }
    s_tele_new = 0U;
    if(out != 0) { *out = s_tele[s_tele_pub]; }
    return 1U;
}
