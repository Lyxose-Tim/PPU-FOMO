#ifndef WIFI_CORE1_SHARED_H
#define WIFI_CORE1_SHARED_H

#include <stdint.h>

#define WIFI_FRAME_WIDTH   (160U)
#define WIFI_FRAME_HEIGHT  (120U)
#define WIFI_FRAME_PIXELS  (WIFI_FRAME_WIDTH * WIFI_FRAME_HEIGHT)

#define WIFI_CORE1_START_MAGIC (0x57494631UL) /* "WIF1" */

typedef enum
{
    WIFI_CORE1_WAITING = 0,
    WIFI_CORE1_INITIALIZING,
    WIFI_CORE1_CONNECTED,
    WIFI_CORE1_WIFI_ERROR,
    WIFI_CORE1_SOCKET_ERROR
} wifi_core1_state_t;

/*
 * CPU0 -> CPU1 single-frame mailbox.
 *
 * This object is placed in the linker script's non-cached LMU shared region.
 * CPU0 only writes frame_rgb565 while frame_ready == 0. CPU1 owns the buffer
 * from frame_ready == 1 until it clears the flag after transmission.
 */
typedef struct
{
    volatile uint32_t start_magic;
    volatile uint32_t frame_ready;
    volatile uint32_t state;
    volatile uint32_t sent_frames;
    volatile uint32_t send_errors;
    volatile uint32_t dropped_frames;
    volatile uint16_t last_send_ms;
    uint16_t frame_rgb565[WIFI_FRAME_PIXELS];
} wifi_core1_shared_t;

extern volatile wifi_core1_shared_t wifi_core1_shared;

#endif
