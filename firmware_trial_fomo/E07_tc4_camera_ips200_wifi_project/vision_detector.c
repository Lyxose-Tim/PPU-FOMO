#include "vision_detector.h"

#if defined(__GNUC__)
#pragma GCC optimize ("O2")
#endif

#define VISION_PIXEL_CAPACITY (VISION_MAX_WIDTH * VISION_MAX_HEIGHT)
#define VISION_STATE_FREE     (0U)
#define VISION_STATE_CYAN     (1U)
#define VISION_STATE_BLACK    (2U)
#define VISION_MODE_ACQUIRE   (0U)
#define VISION_MODE_TRACK_NORMAL (1U)
#define VISION_MODE_TRACK_SMALL  (2U)

typedef struct
{
    uint16 min_x;
    uint16 min_y;
    uint16 max_x;
    uint16 max_y;
    uint32 area;
    uint32 score_sum;
    uint32 value_sum;
    uint32 x_sum;
    uint32 y_sum;
    uint32 xx_sum;
    uint32 yy_sum;
    uint32 xy_sum;
} vision_component_t;

typedef struct
{
    uint16 major_axis_px;
    uint16 minor_axis_px;
    int16 angle_cdeg;
    uint8 valid;
} vision_shape_t;

typedef struct
{
    uint8 locked;
    uint8 hit_frames;
    uint16 lost_frames;
    int16 center_x;
    int16 center_y;
    uint16 width;
    uint16 height;
    int16 observed_x;
    int16 observed_y;
    int16 velocity_x;
    int16 velocity_y;
    int16 predicted_x;
    int16 predicted_y;
    uint8 velocity_valid;
    uint8 small_target;
    uint8 small_enter_frames;
    uint8 small_exit_frames;
    uint32 observed_area;
    uint32 observed_black_area;
    uint32 filtered_area_q1;
} vision_tracker_t;

/* Static, bounded workspace: no heap and no circular-queue overwrite. */
static uint8 vision_state[VISION_PIXEL_CAPACITY];
static uint16 vision_queue[VISION_PIXEL_CAPACITY];
static vision_tracker_t vision_tracker;
static const uint16 *vision_active_image;
static uint16 vision_active_stride;
static uint8 *vision_active_score;

static uint16 vision_min_u16(uint16 a, uint16 b)
{
    return (a < b) ? a : b;
}

static uint16 vision_abs_diff_u16(uint16 a, uint16 b)
{
    return (a > b) ? (a - b) : (b - a);
}

static uint64 vision_abs_i64_to_u64(int64 value)
{
    return (value < 0) ? (uint64)(-value) : (uint64)value;
}

static int16 vision_clamp_i16(int32 value, int16 minimum, int16 maximum)
{
    if(value < minimum) return minimum;
    if(value > maximum) return maximum;
    return (int16)value;
}

static uint64 vision_isqrt_u64(uint64 value)
{
    uint64 result = 0U;
    uint64 bit = (uint64)1U << 62U;

    while(bit > value) bit >>= 2U;
    while(bit != 0U)
    {
        if(value >= result + bit)
        {
            value -= result + bit;
            result = (result >> 1U) + bit;
        }
        else
        {
            result >>= 1U;
        }
        bit >>= 2U;
    }
    return result;
}

/* Integer atan2 approximation; maximum error is suitable for debug display. */
static int16 vision_atan2_cdeg(int64 y, int64 x)
{
    uint64 ax = (x < 0) ? (uint64)(-x) : (uint64)x;
    uint64 ay = (y < 0) ? (uint64)(-y) : (uint64)y;
    uint32 ratio;
    int32 acute;
    int32 angle;

    if((ax == 0U) && (ay == 0U)) return 0;
    if(ax >= ay)
    {
        ratio = (uint32)(ay * 10000U / ax);
        acute = (int32)((uint64)ratio *
                 (5729U - (uint32)((uint64)1229U * ratio / 10000U)) / 10000U);
    }
    else
    {
        ratio = (uint32)(ax * 10000U / ay);
        acute = 9000 - (int32)((uint64)ratio *
                 (5729U - (uint32)((uint64)1229U * ratio / 10000U)) / 10000U);
    }

    if(x >= 0) angle = (y >= 0) ? acute : -acute;
    else angle = (y >= 0) ? (18000 - acute) : (acute - 18000);
    return (int16)angle;
}

static uint8 vision_clamp_u8(uint32 value)
{
    return (value > 255U) ? 255U : (uint8)value;
}

static uint16 vision_clamp_u64_to_u16(uint64 value)
{
    return (value > 65535U) ? 65535U : (uint16)value;
}

void vision_rgb565_to_hsv(uint16 pixel, uint8 *h, uint8 *s, uint8 *v)
{
    uint16 r = (uint16)(((pixel >> 11U) & 0x1FU) * 255U / 31U);
    uint16 g = (uint16)(((pixel >> 5U) & 0x3FU) * 255U / 63U);
    uint16 b = (uint16)((pixel & 0x1FU) * 255U / 31U);
    uint16 max_value = r;
    uint16 min_value = r;
    uint16 delta;
    int32 hue = 0;

    if(g > max_value) max_value = g;
    if(b > max_value) max_value = b;
    if(g < min_value) min_value = g;
    if(b < min_value) min_value = b;
    delta = max_value - min_value;

    if(v != NULL) *v = (uint8)max_value;
    if(s != NULL) *s = (max_value == 0U) ? 0U : (uint8)(delta * 255U / max_value);

    if(delta != 0U)
    {
        if(max_value == r)
        {
            hue = ((int32)g - (int32)b) * 43 / (int32)delta;
        }
        else if(max_value == g)
        {
            hue = 85 + ((int32)b - (int32)r) * 43 / (int32)delta;
        }
        else
        {
            hue = 171 + ((int32)r - (int32)g) * 43 / (int32)delta;
        }
        if(hue < 0) hue += 256;
        if(hue > 255) hue -= 256;
    }
    if(h != NULL) *h = (uint8)hue;
}

uint8 vision_hsv_cyan_score(uint8 h, uint8 s, uint8 v)
{
    uint16 hue_delta = vision_abs_diff_u16(h, VISION_CYAN_H);
    uint16 saturation_delta = vision_abs_diff_u16(s, VISION_CYAN_S);
    uint16 value_delta = vision_abs_diff_u16(v, VISION_CYAN_V);
    uint32 distance;

    if(hue_delta > 128U) hue_delta = 256U - hue_delta;

    /* Hue dominates; S and V keep blue sky and pale highlights dimmer. */
    distance = (uint32)hue_delta * 4U +
               (uint32)saturation_delta / 2U +
               (uint32)value_delta / 3U;
    return (distance >= 255U) ? 0U : (uint8)(255U - distance);
}

static void vision_clear_target(uint16 frame_id, vision_target_t *target)
{
    target->frame_id = frame_id;
    target->center_x = 0;
    target->center_y = 0;
    target->width_px = 0U;
    target->height_px = 0U;
    target->area_px = 0U;
    target->tilt_cdeg = 0;
    target->offset_px = 0;
    target->turn = VISION_TURN_STRAIGHT;
    target->confidence = 0U;
    target->valid = 0U;
    target->black_center_x = 0;
    target->black_center_y = 0;
    target->black_width_px = 0U;
    target->black_height_px = 0U;
    target->black_area_px = 0U;
    target->black_major_axis_px = 0U;
    target->black_minor_axis_px = 0U;
    target->black_angle_cdeg = 0;
    target->lost_frames = vision_tracker.lost_frames;
    target->debug_stage = VISION_STAGE_NO_CYAN;
    target->peak_cyan_score = 0U;
    target->local_search = 0U;
}

static uint8 vision_pixel_value(uint16 index, uint16 width)
{
    uint16 x = index % width;
    uint16 y = index / width;
    uint16 pixel = vision_active_image[(uint32)y * vision_active_stride + x];
    uint16 r = (uint16)(((pixel >> 11U) & 0x1FU) * 255U / 31U);
    uint16 g = (uint16)(((pixel >> 5U) & 0x3FU) * 255U / 63U);
    uint16 b = (uint16)((pixel & 0x1FU) * 255U / 31U);
    uint16 value = (r > g) ? r : g;
    if(b > value) value = b;
    return (uint8)value;
}

static void vision_component_reset(vision_component_t *component,
                                   uint16 width,
                                   uint16 height)
{
    component->min_x = width;
    component->min_y = height;
    component->max_x = 0U;
    component->max_y = 0U;
    component->area = 0U;
    component->score_sum = 0U;
    component->value_sum = 0U;
    component->x_sum = 0U;
    component->y_sum = 0U;
    component->xx_sum = 0U;
    component->yy_sum = 0U;
    component->xy_sum = 0U;
}

static void vision_component_add(vision_component_t *component,
                                 uint16 index,
                                 uint16 width,
                                 uint8 include_cyan_score,
                                 uint8 include_moments)
{
    uint16 x = index % width;
    uint16 y = index / width;

    if(x < component->min_x) component->min_x = x;
    if(x > component->max_x) component->max_x = x;
    if(y < component->min_y) component->min_y = y;
    if(y > component->max_y) component->max_y = y;
    component->area++;
    component->x_sum += x;
    component->y_sum += y;
    component->value_sum += vision_pixel_value(index, width);
    if(include_cyan_score) component->score_sum += vision_active_score[index];
    if(include_moments)
    {
        component->xx_sum += (uint32)x * x;
        component->yy_sum += (uint32)y * y;
        component->xy_sum += (uint32)x * y;
    }
}

static void vision_cyan_try_enqueue(uint16 index, uint32 *tail)
{
    if((*tail < VISION_PIXEL_CAPACITY) &&
       (vision_state[index] == VISION_STATE_FREE) &&
       (vision_active_score[index] >= VISION_CYAN_GROW_SCORE))
    {
        /* Mark on enqueue: a pixel can enter this bounded queue only once. */
        vision_state[index] = VISION_STATE_CYAN;
        vision_queue[*tail] = index;
        (*tail)++;
    }
}

/* Linear four-neighbour flood-fill from one bright HSV-distance seed. */
static void vision_grow_cyan(uint16 seed,
                             uint16 width,
                             uint16 height,
                             uint16 search_x0,
                             uint16 search_x1,
                             uint16 search_y0,
                             uint16 search_y1,
                             vision_component_t *component)
{
    uint32 head = 0U;
    uint32 tail = 1U;

    vision_component_reset(component, width, height);
    vision_state[seed] = VISION_STATE_CYAN;
    vision_queue[0] = seed;

    while(head < tail)
    {
        uint16 index = vision_queue[head++];
        uint16 x = index % width;
        uint16 y = index / width;

        vision_component_add(component, index, width, 1U, 0U);
        if(x > search_x0) vision_cyan_try_enqueue(index - 1U, &tail);
        if(x < search_x1) vision_cyan_try_enqueue(index + 1U, &tail);
        if(y > search_y0) vision_cyan_try_enqueue(index - width, &tail);
        if(y < search_y1) vision_cyan_try_enqueue(index + width, &tail);
    }
}

static uint8 vision_cyan_geometry_ok(const vision_component_t *cyan, uint8 mode)
{
    uint16 width = cyan->max_x - cyan->min_x + 1U;
    uint16 height = cyan->max_y - cyan->min_y + 1U;
    uint32 box_area = (uint32)width * height;
    uint32 fill_x100 = cyan->area * 100U / box_area;

    if(mode == VISION_MODE_TRACK_SMALL)
    {
        if((cyan->area < VISION_TRACK_SMALL_CYAN_AREA_PX) ||
           (width < VISION_TRACK_SMALL_CYAN_WIDTH_PX) ||
           (height < VISION_TRACK_SMALL_CYAN_HEIGHT_PX)) return 0U;
        if(((uint32)width * 100U < (uint32)height * 20U) ||
           ((uint32)height * 100U < (uint32)width * 20U)) return 0U;
        if((fill_x100 < 12U) || (fill_x100 > 92U)) return 0U;
    }
    else if(mode == VISION_MODE_TRACK_NORMAL)
    {
        if((cyan->area < VISION_TRACK_NORMAL_CYAN_AREA_PX) ||
           (width < VISION_TRACK_NORMAL_CYAN_WIDTH_PX) ||
           (height < VISION_TRACK_NORMAL_CYAN_HEIGHT_PX)) return 0U;
        if(((uint32)width * 100U < (uint32)height * 25U) ||
           ((uint32)height * 100U < (uint32)width * 25U)) return 0U;
        if((fill_x100 < 15U) || (fill_x100 > 90U)) return 0U;
    }
    else
    {
        if((cyan->area < VISION_CYAN_MIN_AREA) ||
           (width < VISION_CYAN_MIN_WIDTH) ||
           (height < VISION_CYAN_MIN_HEIGHT)) return 0U;
        if(((uint32)width * 100U < (uint32)height * 35U) ||
           ((uint32)height * 100U < (uint32)width * 35U)) return 0U;
        if((fill_x100 < 18U) || (fill_x100 > 88U)) return 0U;
    }
    return 1U;
}

static uint8 vision_is_dark(uint16 index, uint16 width, uint16 dark_limit)
{
    return (vision_pixel_value(index, width) <= dark_limit) ? 1U : 0U;
}

static void vision_black_try_enqueue(uint16 index,
                                     uint16 width,
                                     uint16 roi_x0,
                                     uint16 roi_x1,
                                     uint16 roi_y0,
                                     uint16 roi_y1,
                                     uint16 dark_limit,
                                     uint32 *tail)
{
    uint16 x = index % width;
    uint16 y = index / width;

    if((*tail < VISION_PIXEL_CAPACITY) &&
       (x >= roi_x0) && (x <= roi_x1) &&
       (y >= roi_y0) && (y <= roi_y1) &&
       (vision_state[index] != VISION_STATE_BLACK) &&
       vision_is_dark(index, width, dark_limit))
    {
        vision_state[index] = VISION_STATE_BLACK;
        vision_queue[*tail] = index;
        (*tail)++;
    }
}

/* Grow the darkest central component; cyan state may be overwritten safely. */
static uint8 vision_grow_black(const vision_component_t *cyan,
                               uint16 width,
                               uint16 height,
                               vision_component_t *black)
{
    uint16 cyan_width = cyan->max_x - cyan->min_x + 1U;
    uint16 cyan_height = cyan->max_y - cyan->min_y + 1U;
    uint16 seed_x0 = cyan->min_x + cyan_width / 5U;
    uint16 seed_x1 = cyan->max_x - cyan_width / 5U;
    uint16 seed_y0 = cyan->min_y + cyan_height / 5U;
    uint16 seed_y1 = cyan->max_y - cyan_height / 5U;
    uint16 grow_x0 = cyan->min_x;
    uint16 grow_x1 = cyan->max_x;
    uint16 grow_y0 = cyan->min_y;
    uint16 grow_y1 = cyan->max_y;
    uint16 cyan_mean_v = (uint16)(cyan->value_sum / cyan->area);
    uint16 dark_limit = (cyan_mean_v > VISION_BLACK_RELATIVE_V_DROP) ?
                        (cyan_mean_v - VISION_BLACK_RELATIVE_V_DROP) : 0U;
    uint16 seed = 0U;
    uint16 darkest = 256U;
    uint16 x;
    uint16 y;
    uint32 head = 0U;
    uint32 tail = 1U;

    if(dark_limit > VISION_BLACK_MAX_V) dark_limit = VISION_BLACK_MAX_V;
    /* Use the central part only to reject unrelated dark seed pixels. */
    for(y = seed_y0; y <= seed_y1; y++)
    {
        for(x = seed_x0; x <= seed_x1; x++)
        {
            uint16 index = y * width + x;
            uint16 value = vision_pixel_value(index, width);
            if(value < darkest)
            {
                darkest = value;
                seed = index;
            }
        }
    }
    if(darkest > dark_limit) return 0U;

    vision_component_reset(black, width, height);
    vision_state[seed] = VISION_STATE_BLACK;
    vision_queue[0] = seed;

    while(head < tail)
    {
        uint16 index = vision_queue[head++];
        uint16 px = index % width;
        uint16 py = index / width;

        vision_component_add(black, index, width, 0U, 1U);
        /* Grow through the complete cyan candidate box, not the seed window. */
        if(px > grow_x0)
            vision_black_try_enqueue(index - 1U, width, grow_x0, grow_x1,
                                     grow_y0, grow_y1, dark_limit, &tail);
        if(px < grow_x1)
            vision_black_try_enqueue(index + 1U, width, grow_x0, grow_x1,
                                     grow_y0, grow_y1, dark_limit, &tail);
        if(py > grow_y0)
            vision_black_try_enqueue(index - width, width, grow_x0, grow_x1,
                                     grow_y0, grow_y1, dark_limit, &tail);
        if(py < grow_y1)
            vision_black_try_enqueue(index + width, width, grow_x0, grow_x1,
                                     grow_y0, grow_y1, dark_limit, &tail);
    }
    return (black->area != 0U) ? 1U : 0U;
}

static vision_shape_t vision_black_shape(const vision_component_t *black)
{
    vision_shape_t shape = {0U, 0U, 0, 0U};
    uint64 area;
    uint64 cxx;
    uint64 cyy;
    int64 cxy;
    uint64 maximum;
    uint8 shift = 0U;
    uint64 sx;
    uint64 sy;
    int64 sxy;
    int64 difference;
    uint64 discriminant;
    uint64 root;
    uint64 major_value;
    uint64 minor_value;
    uint64 major_root;
    uint64 minor_root;
    int32 angle;

    if(black->area == 0U) return shape;
    area = black->area;
    cxx = area * black->xx_sum - (uint64)black->x_sum * black->x_sum;
    cyy = area * black->yy_sum - (uint64)black->y_sum * black->y_sum;
    cxy = (int64)(area * black->xy_sum) -
          (int64)((uint64)black->x_sum * black->y_sum);
    if((cxx == 0U) && (cyy == 0U)) return shape;

    maximum = (cxx > cyy) ? cxx : cyy;
    if(vision_abs_i64_to_u64(cxy) > maximum)
        maximum = vision_abs_i64_to_u64(cxy);
    /* Keep d*d + 4*cxy*cxy below UINT64_MAX. */
    while(maximum > 0x3FFFFFFFU)
    {
        maximum >>= 1U;
        shift++;
    }
    sx = cxx >> shift;
    sy = cyy >> shift;
    sxy = cxy >> shift;
    difference = (int64)sx - (int64)sy;
    discriminant = (uint64)(difference * difference) +
                   4U * (uint64)(sxy * sxy);
    root = vision_isqrt_u64(discriminant);
    major_value = (sx + sy + root) / 2U;
    minor_value = ((sx + sy) > root) ? (sx + sy - root) / 2U : 0U;
    major_value <<= shift;
    minor_value <<= shift;
    major_root = vision_isqrt_u64(major_value);
    minor_root = vision_isqrt_u64(minor_value);
    shape.major_axis_px = vision_clamp_u64_to_u16(
        (4U * major_root + area / 2U) / area);
    shape.minor_axis_px = vision_clamp_u64_to_u16(
        (4U * minor_root + area / 2U) / area);

    angle = vision_atan2_cdeg(2 * cxy, (int64)cxx - (int64)cyy) / 2;
    if(angle >= 9000) angle -= 18000;
    if(angle < -9000) angle += 18000;
    shape.angle_cdeg = (int16)angle;
    shape.valid = (shape.major_axis_px >= shape.minor_axis_px) ? 1U : 0U;
    return shape;
}

static uint8 vision_candidate_continuous(uint16 x,
                                         uint16 y,
                                         uint16 candidate_width,
                                         uint16 candidate_height,
                                         uint8 strict)
{
    uint16 dx;
    uint16 dy;
    uint16 limit_x;
    uint16 limit_y;

    if((vision_tracker.hit_frames == 0U) && !vision_tracker.locked) return 1U;
    dx = vision_abs_diff_u16(x, (uint16)vision_tracker.predicted_x);
    dy = vision_abs_diff_u16(y, (uint16)vision_tracker.predicted_y);
    limit_x = vision_tracker.width + VISION_TRACK_MIN_MARGIN;
    limit_y = vision_tracker.height + VISION_TRACK_MIN_MARGIN;
    if(candidate_width > limit_x) limit_x = candidate_width;
    if(candidate_height > limit_y) limit_y = candidate_height;
    if(strict)
    {
        limit_x = (limit_x + 1U) / 2U;
        limit_y = (limit_y + 1U) / 2U;
    }
    return ((dx <= limit_x) && (dy <= limit_y)) ? 1U : 0U;
}

static uint8 vision_scale_continuous(uint32 cyan_area, uint32 black_area)
{
    if((vision_tracker.observed_area == 0U) ||
       (vision_tracker.observed_black_area == 0U)) return 1U;
    if(cyan_area * VISION_SCALE_RATIO_DENOMINATOR <
       vision_tracker.observed_area * VISION_SCALE_RATIO_MIN_NUMERATOR) return 0U;
    if(cyan_area * VISION_SCALE_RATIO_DENOMINATOR >
       vision_tracker.observed_area * VISION_SCALE_RATIO_MAX_NUMERATOR) return 0U;
    if(black_area * VISION_SCALE_RATIO_DENOMINATOR <
       vision_tracker.observed_black_area * VISION_SCALE_RATIO_MIN_NUMERATOR) return 0U;
    if(black_area * VISION_SCALE_RATIO_DENOMINATOR >
       vision_tracker.observed_black_area * VISION_SCALE_RATIO_MAX_NUMERATOR) return 0U;
    return 1U;
}

static uint8 vision_black_geometry_ok(const vision_component_t *cyan,
                                      const vision_component_t *black,
                                      const vision_shape_t *shape,
                                      uint8 mode,
                                      uint8 require_continuity)
{
    uint16 cw = cyan->max_x - cyan->min_x + 1U;
    uint16 ch = cyan->max_y - cyan->min_y + 1U;
    uint16 bw = black->max_x - black->min_x + 1U;
    uint16 bh = black->max_y - black->min_y + 1U;
    uint16 ccx = cyan->min_x + cw / 2U;
    uint16 ccy = cyan->min_y + ch / 2U;
    uint16 bcx;
    uint16 bcy;
    uint16 minimum_area = VISION_BLACK_ACQUIRE_AREA_PX;
    uint16 minimum_minor = VISION_BLACK_ACQUIRE_MINOR_PX;
    uint16 minimum_v_drop = VISION_BLACK_ACQUIRE_V_DROP;
    uint16 center_limit_x100 = ((cw <= 40U) || (ch <= 30U)) ? 30U : 22U;
    uint16 cyan_mean_v;
    uint16 black_mean_v;

    if(mode == VISION_MODE_TRACK_SMALL)
    {
        minimum_area = VISION_TRACK_SMALL_BLACK_AREA_PX;
        minimum_minor = VISION_TRACK_SMALL_BLACK_MINOR_PX;
        minimum_v_drop = VISION_TRACK_SMALL_V_DROP;
    }
    else if(mode == VISION_MODE_TRACK_NORMAL)
    {
        minimum_area = VISION_TRACK_NORMAL_BLACK_AREA_PX;
        minimum_minor = VISION_TRACK_NORMAL_BLACK_MINOR_PX;
        minimum_v_drop = VISION_TRACK_NORMAL_V_DROP;
    }

    if((cyan->area == 0U) || (black->area == 0U) ||
       (cw == 0U) || (ch == 0U) || (bw == 0U) || (bh == 0U) ||
       !shape->valid || (black->area < minimum_area) ||
       (shape->minor_axis_px < minimum_minor)) return 0U;
    bcx = (uint16)((black->x_sum + black->area / 2U) / black->area);
    bcy = (uint16)((black->y_sum + black->area / 2U) / black->area);
    if((vision_abs_diff_u16(ccx, bcx) * 100U > cw * center_limit_x100) ||
       (vision_abs_diff_u16(ccy, bcy) * 100U > ch * center_limit_x100)) return 0U;
    cyan_mean_v = (uint16)(cyan->value_sum / cyan->area);
    black_mean_v = (uint16)(black->value_sum / black->area);
    if((black_mean_v >= cyan_mean_v) ||
       (cyan_mean_v - black_mean_v < minimum_v_drop)) return 0U;
    if(require_continuity)
    {
        if(!vision_candidate_continuous(bcx, bcy, cw, ch,
                                        (mode == VISION_MODE_ACQUIRE) ? 1U : 0U)) return 0U;
        if(!vision_scale_continuous(cyan->area, black->area)) return 0U;
    }
    return 1U;
}

static uint8 vision_candidate_confidence(const vision_component_t *cyan,
                                         const vision_component_t *black,
                                         const vision_shape_t *shape,
                                         uint8 mode)
{
    uint16 cw = cyan->max_x - cyan->min_x + 1U;
    uint16 ch = cyan->max_y - cyan->min_y + 1U;
    uint16 bw = black->max_x - black->min_x + 1U;
    uint16 bh = black->max_y - black->min_y + 1U;
    uint16 ccx = cyan->min_x + cw / 2U;
    uint16 ccy = cyan->min_y + ch / 2U;
    uint16 bcx = (uint16)((black->x_sum + black->area / 2U) / black->area);
    uint16 bcy = (uint16)((black->y_sum + black->area / 2U) / black->area);
    uint16 cyan_mean_v = (uint16)(cyan->value_sum / cyan->area);
    uint16 black_mean_v = (uint16)(black->value_sum / black->area);
    uint16 value_drop = (cyan_mean_v > black_mean_v) ?
                        (uint16)(cyan_mean_v - black_mean_v) : 0U;
    uint16 center_error;
    uint16 shape_score;
    uint16 fill_x100 = (uint16)(black->area * 100U / ((uint32)bw * bh));
    uint16 axis_ratio_x100 = (shape->major_axis_px != 0U) ?
        (uint16)((uint32)shape->minor_axis_px * 100U / shape->major_axis_px) : 0U;
    uint32 mean_score = cyan->score_sum / cyan->area;
    uint32 confidence = 0U;

    confidence += vision_min_u16((uint16)(mean_score / 8U),
                                 VISION_CONFIDENCE_CYAN_MAX);
    confidence += vision_min_u16((uint16)(value_drop / 3U),
                                 VISION_CONFIDENCE_V_DROP_MAX);
    center_error = (uint16)((uint32)vision_abs_diff_u16(ccx, bcx) * 10U / cw +
                            (uint32)vision_abs_diff_u16(ccy, bcy) * 10U / ch);
    confidence += VISION_CONFIDENCE_CENTER_MAX -
                  vision_min_u16(center_error, VISION_CONFIDENCE_CENTER_MAX);
    shape_score = vision_min_u16((uint16)(black->area / 4U), 10U) +
                  vision_min_u16((uint16)(shape->minor_axis_px * 2U), 10U);
    confidence += vision_min_u16(shape_score, VISION_CONFIDENCE_SHAPE_MAX);
    if(mode != VISION_MODE_ACQUIRE)
    {
        uint16 dx = vision_abs_diff_u16(bcx, (uint16)vision_tracker.predicted_x);
        uint16 dy = vision_abs_diff_u16(bcy, (uint16)vision_tracker.predicted_y);
        uint16 distance_score = (uint16)((uint32)dx * 8U /
            (vision_tracker.width + VISION_TRACK_MIN_MARGIN) +
            (uint32)dy * 8U / (vision_tracker.height + VISION_TRACK_MIN_MARGIN));
        confidence += VISION_CONFIDENCE_TRACK_MAX -
                      vision_min_u16(distance_score, VISION_CONFIDENCE_TRACK_MAX);
    }
    /* Shape irregularity is bounded confidence evidence, never a hard gate. */
    if(fill_x100 < 25U) confidence =
        (confidence > VISION_CONFIDENCE_SHAPE_PENALTY) ?
        confidence - VISION_CONFIDENCE_SHAPE_PENALTY : 0U;
    if(axis_ratio_x100 < 12U) confidence =
        (confidence > VISION_CONFIDENCE_SHAPE_PENALTY) ?
        confidence - VISION_CONFIDENCE_SHAPE_PENALTY : 0U;
    return (confidence > 100U) ? 100U : vision_clamp_u8(confidence);
}

static void vision_reset_motion(void)
{
    vision_tracker.velocity_x = 0;
    vision_tracker.velocity_y = 0;
    vision_tracker.velocity_valid = 0U;
}

static void vision_reset_scale(void)
{
    vision_tracker.small_target = 0U;
    vision_tracker.small_enter_frames = 0U;
    vision_tracker.small_exit_frames = 0U;
    vision_tracker.observed_area = 0U;
    vision_tracker.observed_black_area = 0U;
    vision_tracker.filtered_area_q1 = 0U;
}

static uint8 vision_mode_confidence(uint8 mode)
{
    if(mode == VISION_MODE_TRACK_SMALL) return VISION_TRACK_SMALL_CONFIDENCE;
    if(mode == VISION_MODE_TRACK_NORMAL) return VISION_TRACK_NORMAL_CONFIDENCE;
    return VISION_ACQUIRE_CONFIDENCE;
}

static void vision_update_scale_state(const vision_target_t *target)
{
    uint32 filtered_area;

    if(vision_tracker.filtered_area_q1 == 0U)
        vision_tracker.filtered_area_q1 = target->area_px * 2U;
    else
        vision_tracker.filtered_area_q1 =
            (vision_tracker.filtered_area_q1 + target->area_px * 2U + 1U) / 2U;
    filtered_area = (vision_tracker.filtered_area_q1 + 1U) / 2U;

    if(!vision_tracker.small_target)
    {
        vision_tracker.small_exit_frames = 0U;
        if(filtered_area <= VISION_SMALL_ENTER_CYAN_AREA_PX)
        {
            if(vision_tracker.small_enter_frames < VISION_SMALL_STATE_CONFIRM_FRAMES)
                vision_tracker.small_enter_frames++;
            if(vision_tracker.small_enter_frames >= VISION_SMALL_STATE_CONFIRM_FRAMES)
            {
                vision_tracker.small_target = 1U;
                vision_tracker.small_enter_frames = 0U;
            }
        }
        else
        {
            vision_tracker.small_enter_frames = 0U;
        }
    }
    else
    {
        vision_tracker.small_enter_frames = 0U;
        if(filtered_area >= VISION_SMALL_EXIT_CYAN_AREA_PX)
        {
            if(vision_tracker.small_exit_frames < VISION_SMALL_STATE_CONFIRM_FRAMES)
                vision_tracker.small_exit_frames++;
            if(vision_tracker.small_exit_frames >= VISION_SMALL_STATE_CONFIRM_FRAMES)
            {
                vision_tracker.small_target = 0U;
                vision_tracker.small_exit_frames = 0U;
            }
        }
        else
        {
            vision_tracker.small_exit_frames = 0U;
        }
    }

    vision_tracker.observed_area = target->area_px;
    vision_tracker.observed_black_area = target->black_area_px;
}

static void vision_update_prediction(uint16 image_width, uint16 image_height)
{
    vision_tracker.predicted_x = vision_clamp_i16(
        (int32)vision_tracker.center_x + vision_tracker.velocity_x,
        0, (int16)(image_width - 1U));
    vision_tracker.predicted_y = vision_clamp_i16(
        (int32)vision_tracker.center_y + vision_tracker.velocity_y,
        0, (int16)(image_height - 1U));
}

static void vision_apply_tracking(uint16 image_width,
                                  uint16 image_height,
                                  uint16 frame_id,
                                  vision_target_t *target,
                                  uint8 candidate_mode)
{
    uint8 threshold = vision_mode_confidence(candidate_mode);
    uint8 observed = (target->confidence >= threshold) ? 1U : 0U;

    if(observed)
    {
        int16 measured_x = 0;
        int16 measured_y = 0;
        uint8 was_locked = vision_tracker.locked;
        uint8 had_gap = (vision_tracker.lost_frames != 0U) ? 1U : 0U;

        vision_tracker.lost_frames = 0U;
        if(vision_tracker.hit_frames < VISION_CONFIRM_FRAMES)
            vision_tracker.hit_frames++;

        if(was_locked)
        {
            if(vision_tracker.velocity_valid && !had_gap)
            {
                measured_x = vision_clamp_i16(
                    (int32)target->center_x - vision_tracker.observed_x,
                    VISION_TRACK_MAX_VELOCITY_X * -1,
                    VISION_TRACK_MAX_VELOCITY_X);
                measured_y = vision_clamp_i16(
                    (int32)target->center_y - vision_tracker.observed_y,
                    VISION_TRACK_MAX_VELOCITY_Y * -1,
                    VISION_TRACK_MAX_VELOCITY_Y);
                vision_tracker.velocity_x = (int16)(
                    (vision_tracker.velocity_x + measured_x) /
                    (1 << VISION_TRACK_VELOCITY_EMA_SHIFT));
                vision_tracker.velocity_y = (int16)(
                    (vision_tracker.velocity_y + measured_y) /
                    (1 << VISION_TRACK_VELOCITY_EMA_SHIFT));
            }
            else
            {
                vision_tracker.velocity_valid = 1U;
            }
            /* EMA alpha=1/2 limits jitter without a long control delay. */
            vision_tracker.center_x = (int16)((vision_tracker.center_x + target->center_x) / 2);
            vision_tracker.center_y = (int16)((vision_tracker.center_y + target->center_y) / 2);
            vision_tracker.width = (uint16)((vision_tracker.width + target->width_px) / 2U);
            vision_tracker.height = (uint16)((vision_tracker.height + target->height_px) / 2U);
        }
        else
        {
            vision_tracker.center_x = target->center_x;
            vision_tracker.center_y = target->center_y;
            vision_tracker.width = target->width_px;
            vision_tracker.height = target->height_px;
            if(vision_tracker.hit_frames >= VISION_CONFIRM_FRAMES)
            {
                vision_tracker.locked = 1U;
                vision_reset_motion();
            }
        }
        vision_tracker.observed_x = target->center_x;
        vision_tracker.observed_y = target->center_y;
        vision_update_scale_state(target);
        if(vision_tracker.locked) vision_tracker.velocity_valid = 1U;
        vision_update_prediction(image_width, image_height);
        target->valid = vision_tracker.locked;
    }
    else
    {
        vision_tracker.hit_frames = 0U;
        if(vision_tracker.lost_frames < 65535U) vision_tracker.lost_frames++;
        if(vision_tracker.lost_frames >= VISION_MAX_LOST_FRAMES)
        {
            vision_tracker.locked = 0U;
            vision_tracker.hit_frames = 0U;
            vision_reset_motion();
            vision_tracker.width = 0U;
            vision_tracker.height = 0U;
            vision_reset_scale();
        }
        target->valid = 0U;
    }

    if(target->valid)
    {
        target->center_x = vision_tracker.center_x;
        target->center_y = vision_tracker.center_y;
        target->width_px = vision_tracker.width;
        target->height_px = vision_tracker.height;
        target->offset_px = target->center_x - (int16)(image_width / 2U);
        if(target->center_x < (int16)(image_width / 3U)) target->turn = VISION_TURN_LEFT;
        else if(target->center_x >= (int16)((uint32)image_width * 2U / 3U)) target->turn = VISION_TURN_RIGHT;
        else target->turn = VISION_TURN_STRAIGHT;
    }
    target->frame_id = frame_id;
    target->lost_frames = vision_tracker.lost_frames;
}

uint8 vision_detector_process_rgb565(const uint16 *image,
                                     uint16 width,
                                     uint16 height,
                                     uint16 stride,
                                     uint16 frame_id,
                                     uint8 *hsv_score,
                                     vision_target_t *target)
{
    uint16 search_x0 = 0U;
    uint16 search_x1;
    uint16 search_y0 = 0U;
    uint16 search_y1;
    uint8 local_search = 0U;
    uint8 debug_stage = VISION_STAGE_NO_CYAN;
    uint8 peak_cyan_score = 0U;
    uint8 best_mode = VISION_MODE_ACQUIRE;
    vision_target_t best;

    if(target == NULL) return 0U;
    vision_clear_target(frame_id, target);
    vision_clear_target(frame_id, &best);
    if((image == NULL) || (hsv_score == NULL) ||
       (width == 0U) || (height == 0U) ||
       (width > VISION_MAX_WIDTH) || (height > VISION_MAX_HEIGHT) ||
       (stride < width))
    {
        vision_tracker.locked = 0U;
        vision_tracker.hit_frames = 0U;
        vision_tracker.lost_frames = 0U;
        vision_tracker.width = 0U;
        vision_tracker.height = 0U;
        vision_reset_motion();
        vision_reset_scale();
        return 0U;
    }

    vision_active_image = image;
    vision_active_stride = stride;
    vision_active_score = hsv_score;
    search_x1 = width - 1U;
    search_y1 = height - 1U;

    /* Confirming and locked tracks may use a bounded local search window. */
    if((vision_tracker.locked || (vision_tracker.hit_frames != 0U)) &&
       (vision_tracker.width != 0U) && (vision_tracker.height != 0U))
    {
        uint16 margin_x = (vision_tracker.width > VISION_TRACK_MIN_MARGIN) ?
                          vision_tracker.width : VISION_TRACK_MIN_MARGIN;
        uint16 margin_y = (vision_tracker.height > VISION_TRACK_MIN_MARGIN) ?
                          vision_tracker.height : VISION_TRACK_MIN_MARGIN;
        uint32 lost_margin = (uint32)vision_tracker.lost_frames *
                             VISION_TRACK_LOST_MARGIN_STEP;
        int16 roi_center_x = vision_tracker.predicted_x;
        int16 roi_center_y = vision_tracker.predicted_y;
        int32 left;
        int32 right;
        int32 top;
        int32 bottom;

        if(lost_margin > width) lost_margin = width;
        margin_x = vision_clamp_u64_to_u16((uint64)margin_x + lost_margin);
        margin_y = vision_clamp_u64_to_u16((uint64)margin_y + lost_margin);
        if(margin_x > VISION_TRACK_MAX_MARGIN) margin_x = VISION_TRACK_MAX_MARGIN;
        if(margin_y > VISION_TRACK_MAX_MARGIN) margin_y = VISION_TRACK_MAX_MARGIN;
        left = (int32)roi_center_x -
                     (int32)(vision_tracker.width / 2U) - margin_x;
        right = (int32)roi_center_x +
                      (int32)(vision_tracker.width / 2U) + margin_x;
        top = (int32)roi_center_y -
                    (int32)(vision_tracker.height / 2U) - margin_y;
        bottom = (int32)roi_center_y +
                       (int32)(vision_tracker.height / 2U) + margin_y;

        search_x0 = (left > 0) ? (uint16)left : 0U;
        search_y0 = (top > 0) ? (uint16)top : 0U;
        search_x1 = (right < (int32)width) ? (uint16)right : width - 1U;
        search_y1 = (bottom < (int32)height) ? (uint16)bottom : height - 1U;
        local_search = 1U;
    }

    for(;;)
    {
        uint16 x;
        uint16 y;
        uint32 best_rank = 0U;
        uint8 search_mode = (local_search && vision_tracker.locked) ?
                            (vision_tracker.small_target ?
                             VISION_MODE_TRACK_SMALL : VISION_MODE_TRACK_NORMAL) :
                            VISION_MODE_ACQUIRE;
        uint8 require_continuity = ((vision_tracker.hit_frames != 0U) ||
                                    vision_tracker.locked) ? 1U : 0U;

        vision_clear_target(frame_id, &best);
        debug_stage = VISION_STAGE_NO_CYAN;
        peak_cyan_score = 0U;
        for(y = search_y0; y <= search_y1; y++)
        {
            for(x = search_x0; x <= search_x1; x++)
            {
                uint16 index = y * width + x;
                uint8 h;
                uint8 s;
                uint8 v;

                vision_rgb565_to_hsv(image[(uint32)y * stride + x], &h, &s, &v);
                vision_active_score[index] = vision_hsv_cyan_score(h, s, v);
                if(vision_active_score[index] > peak_cyan_score)
                    peak_cyan_score = vision_active_score[index];
                vision_state[index] = VISION_STATE_FREE;
            }
        }

        for(y = search_y0; y <= search_y1; y++)
        {
            for(x = search_x0; x <= search_x1; x++)
            {
                uint16 index = y * width + x;
                if((vision_state[index] == VISION_STATE_FREE) &&
                   (vision_active_score[index] >= VISION_CYAN_SEED_SCORE))
                {
                    vision_component_t cyan;
                    vision_component_t black;
                    vision_shape_t shape;
                    uint8 confidence;
                    uint32 rank;

                    if(debug_stage < VISION_STAGE_CYAN_SEED)
                        debug_stage = VISION_STAGE_CYAN_SEED;
                    vision_grow_cyan(index, width, height,
                                     search_x0, search_x1, search_y0, search_y1,
                                     &cyan);
                    if(local_search &&
                       (((search_x0 > 0U) && (cyan.min_x == search_x0)) ||
                        ((search_x1 + 1U < width) && (cyan.max_x == search_x1)) ||
                        ((search_y0 > 0U) && (cyan.min_y == search_y0)) ||
                        ((search_y1 + 1U < height) && (cyan.max_y == search_y1))))
                    {
                        /* A component cut by the prediction window needs full-frame recovery. */
                        continue;
                    }
                    if(!vision_cyan_geometry_ok(&cyan, search_mode)) continue;
                    if(debug_stage < VISION_STAGE_CYAN_GEOMETRY)
                        debug_stage = VISION_STAGE_CYAN_GEOMETRY;
                    if(!vision_grow_black(&cyan, width, height, &black)) continue;
                    if(debug_stage < VISION_STAGE_BLACK_COMPONENT)
                        debug_stage = VISION_STAGE_BLACK_COMPONENT;
                    shape = vision_black_shape(&black);
                    if(!vision_black_geometry_ok(&cyan, &black, &shape,
                                                 search_mode,
                                                 require_continuity)) continue;
                    if(debug_stage < VISION_STAGE_BLACK_GEOMETRY)
                        debug_stage = VISION_STAGE_BLACK_GEOMETRY;

                    confidence = vision_candidate_confidence(&cyan, &black, &shape,
                                                             search_mode);
                    if(confidence < vision_mode_confidence(search_mode)) continue;
                    rank = (uint32)confidence * 1000U +
                           vision_min_u16((uint16)cyan.area, 999U);
                    if(rank > best_rank)
                    {
                        best_rank = rank;
                        vision_clear_target(frame_id, &best);
                        best.width_px = cyan.max_x - cyan.min_x + 1U;
                        best.height_px = cyan.max_y - cyan.min_y + 1U;
                        best.area_px = cyan.area;
                        /* The component centroid is accumulated during flood-fill. */
                        best.black_center_x = (int16)((black.x_sum + black.area / 2U) / black.area);
                        best.black_center_y = (int16)((black.y_sum + black.area / 2U) / black.area);
                        best.center_x = best.black_center_x;
                        best.center_y = best.black_center_y;
                        best.black_width_px = black.max_x - black.min_x + 1U;
                        best.black_height_px = black.max_y - black.min_y + 1U;
                        best.black_area_px = black.area;
                        best.black_major_axis_px = shape.major_axis_px;
                        best.black_minor_axis_px = shape.minor_axis_px;
                        best.black_angle_cdeg = shape.angle_cdeg;
                        best.confidence = confidence;
                        best_mode = search_mode;
                        debug_stage = VISION_STAGE_CANDIDATE;
                    }
                }
            }
        }

        if((best_rank != 0U) || !local_search) break;

        /* A fast move outside the prediction window is recovered this frame. */
        local_search = 0U;
        search_x0 = 0U;
        search_y0 = 0U;
        search_x1 = width - 1U;
        search_y1 = height - 1U;
    }

    best.debug_stage = debug_stage;
    best.peak_cyan_score = peak_cyan_score;
    best.local_search = local_search;
    *target = best;
    vision_apply_tracking(width, height, frame_id, target, best_mode);
    return target->valid;
}
