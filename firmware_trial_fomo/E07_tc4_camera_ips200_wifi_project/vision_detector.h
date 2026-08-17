#ifndef VISION_DETECTOR_H
#define VISION_DETECTOR_H

#if defined(VISION_HOST_TEST)
#include <stdint.h>
typedef uint8_t uint8;
typedef int8_t int8;
typedef uint16_t uint16;
typedef int16_t int16;
typedef uint32_t uint32;
typedef int32_t int32;
typedef uint64_t uint64;
typedef int64_t int64;
#else
#include "zf_common_typedef.h"
#endif

#define VISION_MAX_WIDTH                 (160U)
#define VISION_MAX_HEIGHT                (120U)

/* HSV uses H=0..255 for 0..360 degrees and S/V=0..255. */
#define VISION_CYAN_H                    (130U)
#define VISION_CYAN_S                    (245U)
#define VISION_CYAN_V                    (220U)
#define VISION_CYAN_SEED_SCORE           (170U)
#define VISION_CYAN_GROW_SCORE           (105U)
#define VISION_CYAN_MIN_AREA             (48U)
#define VISION_CYAN_MIN_WIDTH            (8U)
#define VISION_CYAN_MIN_HEIGHT           (8U)

#define VISION_BLACK_MAX_V               (120U)
#define VISION_BLACK_RELATIVE_V_DROP      (45U)

/* First-pass calibration values: tune from raw images and TC4D7 tests. */
#define VISION_BLACK_ACQUIRE_MINOR_PX      (5U)
#define VISION_BLACK_ACQUIRE_AREA_PX      (32U)
#define VISION_BLACK_ACQUIRE_V_DROP        (25U)
#define VISION_ACQUIRE_CONFIDENCE          (65U)

/* Locked local tracking: normal is intermediate, small is most permissive. */
#define VISION_TRACK_NORMAL_CYAN_AREA_PX   (24U)
#define VISION_TRACK_NORMAL_CYAN_WIDTH_PX   (4U)
#define VISION_TRACK_NORMAL_CYAN_HEIGHT_PX  (4U)
#define VISION_TRACK_NORMAL_BLACK_AREA_PX  (10U)
#define VISION_TRACK_NORMAL_BLACK_MINOR_PX  (3U)
#define VISION_TRACK_NORMAL_V_DROP          (20U)
#define VISION_TRACK_NORMAL_CONFIDENCE      (55U)

#define VISION_TRACK_SMALL_CYAN_AREA_PX    (16U)
#define VISION_TRACK_SMALL_CYAN_WIDTH_PX    (4U)
#define VISION_TRACK_SMALL_CYAN_HEIGHT_PX   (4U)
#define VISION_TRACK_SMALL_BLACK_AREA_PX    (5U)
#define VISION_TRACK_SMALL_BLACK_MINOR_PX   (2U)
#define VISION_TRACK_SMALL_V_DROP           (18U)
#define VISION_TRACK_SMALL_CONFIDENCE       (45U)

/* Scale hysteresis is driven only by accepted real observations. */
#define VISION_SMALL_ENTER_CYAN_AREA_PX     (48U)
#define VISION_SMALL_EXIT_CYAN_AREA_PX      (64U)
#define VISION_SMALL_STATE_CONFIRM_FRAMES    (2U)
/* 0.5x <= current/reference <= 1.6x, expressed by integer cross-products. */
#define VISION_SCALE_RATIO_DENOMINATOR       (10U)
#define VISION_SCALE_RATIO_MIN_NUMERATOR      (5U)
#define VISION_SCALE_RATIO_MAX_NUMERATOR     (16U)
#define VISION_CONFIRM_FRAMES             (2U)
#define VISION_MAX_LOST_FRAMES            (3U)
#define VISION_TRACK_MIN_MARGIN           (16U)
#define VISION_TRACK_LOST_MARGIN_STEP       (8U)
#define VISION_TRACK_MAX_MARGIN            (80U)
#define VISION_TRACK_MAX_VELOCITY_X        (12)
#define VISION_TRACK_MAX_VELOCITY_Y        (10)
/* Integer velocity EMA: new = (old + measured) / 2. */
#define VISION_TRACK_VELOCITY_EMA_SHIFT     (1U)

/* Confidence sub-scores; the total is saturated to 0..100. */
#define VISION_CONFIDENCE_CYAN_MAX          (25U)
#define VISION_CONFIDENCE_V_DROP_MAX        (20U)
#define VISION_CONFIDENCE_CENTER_MAX        (20U)
#define VISION_CONFIDENCE_SHAPE_MAX         (20U)
#define VISION_CONFIDENCE_TRACK_MAX         (15U)
#define VISION_CONFIDENCE_SHAPE_PENALTY      (5U)

#define VISION_TURN_LEFT                  (-1)
#define VISION_TURN_STRAIGHT              (0)
#define VISION_TURN_RIGHT                 (1)

typedef struct
{
    uint16 frame_id;
    int16  center_x;
    int16  center_y;
    uint16 width_px;
    uint16 height_px;
    uint32 area_px;
    int16  tilt_cdeg;
    int16  offset_px;
    int8   turn;
    uint8  confidence;
    uint8  valid;

    int16  black_center_x;
    int16  black_center_y;
    uint16 black_width_px;
    uint16 black_height_px;
    uint32 black_area_px;
    /* Full equivalent-ellipse axes in pixels, estimated from central moments. */
    uint16 black_major_axis_px;
    uint16 black_minor_axis_px;
    /* Major-axis angle in 0.01 degree, normalized to [-9000, 9000). */
    int16  black_angle_cdeg;
    uint16 lost_frames;
    uint8  debug_stage;
    uint8  peak_cyan_score;
    uint8  local_search;
} vision_target_t;

#define VISION_STAGE_NO_CYAN              (0U)
#define VISION_STAGE_CYAN_SEED            (1U)
#define VISION_STAGE_CYAN_GEOMETRY        (2U)
#define VISION_STAGE_BLACK_COMPONENT      (3U)
#define VISION_STAGE_BLACK_GEOMETRY       (4U)
#define VISION_STAGE_CANDIDATE             (5U)

/* RGB565 is in normal numeric layout: RRRRRGGG GGGBBBBB. */
void vision_rgb565_to_hsv(uint16 pixel, uint8 *h, uint8 *s, uint8 *v);

/* 0 means far from cyan, 255 means a near-perfect target-colour match. */
uint8 vision_hsv_cyan_score(uint8 h, uint8 s, uint8 v);

/*
 * Converts RGB565 to an HSV-distance grey image, grows bright seeds with a
 * bounded linear four-neighbour flood-fill, confirms the central dark
 * component inside the cyan ROI, and obtains its centre from its centroid.
 * After the first plausible hit, HSV conversion and seed search use a window
 * around the prior target; a local miss falls back to a full-frame scan in
 * the same frame.
 * hsv_score is a caller-owned width*height working/output buffer.
 */
uint8 vision_detector_process_rgb565(const uint16 *image,
                                     uint16 width,
                                     uint16 height,
                                     uint16 stride,
                                     uint16 frame_id,
                                     uint8 *hsv_score,
                                     vision_target_t *target);

#endif
