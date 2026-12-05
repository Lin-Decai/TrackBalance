#include "segmented_track.h"
#include <math.h>
#include <string.h>

typedef struct {
    int16_t x, y;
    uint16_t length;
    int16_t heading;
} TrackNode;

/* Generated from the named physical nodes in tools/track/track.json. */
#include "segmented_track_data.h"
#define LAST_SEG ((uint8_t)(sizeof(kOptical) / sizeof(kOptical[0]) - 2U))

Mode3Params g_mode3;
static Mode3Status s;
static uint32_t entered, last_turn;
static float angle_at_entry, ramped_speed;
static uint32_t blank_ms, center_ms;
static uint8_t seen, first, previous, corner_pending, turned;
static int8_t last_side;
static uint8_t reverse;
static float start_along;
static uint8_t start_segment, start_optical, left_optical, at_finish, edge_pending;
static uint32_t edge_since;

static float clamp(float v, float lo, float hi)
{
    return v < lo ? lo : v > hi ? hi : v;
}

float Mode3_WrapDegrees(float angle)
{
    float magnitude = fabsf(angle);
    if (magnitude < 360.0f) return angle;
    if (!isfinite(angle)) return 0.0f;
    /* Reduce large corrections in logarithmic time, even if subtracting 360
     * from the original float would round back to the same number. */
    float period = 360.0f;
    while (magnitude >= period * 2.0f) period *= 2.0f;
    do {
        if (magnitude >= period) magnitude -= period;
        period *= 0.5f;
    } while (period >= 360.0f);
    return angle < 0.0f ? -magnitude : magnitude;
}

static float angle_error(float target, float actual)
{
    float d = Mode3_WrapDegrees(target - actual);
    if (d > 180.0f) d -= 360.0f;
    if (d < -180.0f) d += 360.0f;
    return d;
}

static uint8_t outer(uint8_t mask)
{
    return mask == 1U || mask == 16U;
}

static uint8_t corner90(uint8_t mask)
{
    return mask == 3U || mask == 7U || mask == 15U ||
           mask == 24U || mask == 28U || mask == 30U;
}

static uint8_t narrow(uint8_t mask)
{
    return mask == 4U || Mode3_StraightOffset(mask);
}

static void enter(uint8_t phase, float heading, uint32_t now)
{
    s.phase = phase;
    entered = now;
    angle_at_entry = heading;
    center_ms = 0;
    if (phase == MODE3_TURN || phase == MODE3_BACK ||
        phase == MODE3_SEARCH_BACK || phase == MODE3_SEARCH) {
        s.turn = 0;
        ramped_speed = 0;
        s.reset_speed = 1;
    }
}

void Mode3_Defaults(void)
{
    /* Every initial value is a whole number or has at most three decimal
     * places. Store large whole defaults with the high bit set. */
    static const uint16_t defaults[] = {
#define P(name, value, kind) \
        ((value) >= 32 ? (uint16_t)((uint16_t)(value) | 0x8000U) \
                       : (uint16_t)((value) * 1000.0f + 0.5f)),
        MODE3_PARAMS(P, P)
#undef P
    };
    _Static_assert(sizeof(g_mode3) == 2U * sizeof(defaults), "mode 3 floats and encoded defaults match");
    for (uint16_t i = 0; i < sizeof(defaults) / sizeof(defaults[0]); ++i) {
        uint16_t v = defaults[i];
        float value = (v & 0x8000U) ? (float)(v & 0x7fffU) : (float)v / 1000.0f;
        memcpy((uint8_t *)&g_mode3 + i * sizeof(value), &value, sizeof(value));
    }
}

void Mode3_Reset(void)
{
    s = (Mode3Status){0};
    entered = last_turn = 0;
    angle_at_entry = ramped_speed = 0;
    blank_ms = center_ms = 0;
    seen = first = previous = corner_pending = turned = 0;
    last_side = 0;
    reverse = 0;
    start_optical = left_optical = at_finish = edge_pending = 0;
}

static float project(uint8_t seg, float x, float y, float *across)
{
    const TrackNode *a = &kOptical[seg];
    const TrackNode *b = a + 1;
    float ux = (float)(b->x - a->x) / (float)a->length;
    float uy = (float)(b->y - a->y) / (float)a->length;
    *across = (y - a->y) * ux - (x - a->x) * uy;
    float along = (x - a->x) * ux + (y - a->y) * uy;
    if (reverse) {
        *across = -*across;
        along = a->length - along;
    }
    return along;
}

uint8_t Mode3_Start(uint16_t map_seg, float x, float y, uint8_t reversed)
{
    Mode3_Reset();
    reverse = reversed;
    if (map_seg < MODE3_M02_M01_QUARTER_WP || map_seg > MODE3_M27_M28_MID_WP) return 0;
    float cross;
    if (map_seg == MODE3_M02_M01_QUARTER_WP || map_seg == MODE3_M27_M28_MID_WP) {
        uint8_t endpoint = map_seg == MODE3_M02_M01_QUARTER_WP ? 0U : LAST_SEG;
        float along = project(endpoint, x, y, &cross);
        uint8_t entering = (endpoint == 0U) != reverse;
        if (entering ? along < 0.0f : along >= (float)kOptical[endpoint].length) return 0;
    }
    float best = 1e9f;
    for (uint8_t i = 0; i <= LAST_SEG; ++i) {
        float along = project(i, x, y, &cross);
        float over = along - clamp(along, 0, (float)kOptical[i].length);
        float d = cross * cross + over * over;
        if (d < best) {
            best = d;
            s.segment = i;
            start_along = along;
        }
    }
    start_segment = s.segment;
    start_optical = 1;
    s.phase = MODE3_LINE;
    s.reset_speed = 1;
    return 1;
}

void Mode3_EnterOptical(float heading)
{
    s.segment = reverse ? LAST_SEG : 0U;
    s.phase = MODE3_LINE;
    s.corner = 0;
    s.reason = 0;
    s.reset_speed = 1;
    angle_at_entry = heading;
    s.wheel_mean = ramped_speed = 0.0f;
    blank_ms = center_ms = 0;
    previous = turned = 0;
    last_side = 0;
    edge_pending = 0;
}

uint8_t Mode3_IsOptical(void) { return s.phase != MODE3_HYBRID; }
uint8_t Mode3_AtOpticalFinish(void) { return at_finish; }
uint8_t Mode3_StartedOptical(void) { return start_optical; }
uint8_t Mode3_TakeSpeedReset(void)
{
    uint8_t reset = s.reset_speed;
    s.reset_speed = 0;
    return reset;
}
const Mode3Status *Mode3_Get(void) { return &s; }

void Mode3_SetPitchRate(float rate_dps)
{
    s.pitch_rate = rate_dps;
}

static void finish_turn(uint8_t success, uint8_t mask, float heading, uint32_t now)
{
    turned = success && narrow(mask);
    last_turn = now;
    enter(success ? MODE3_LINE : MODE3_RECOVER, heading, now);
    blank_ms = 0;
    s.reset_speed = 1;
    s.pwm = g_mode3.O3_PWM;
    s.speed = success ? g_mode3.O3_SPEED : 0.0f;
    s.steer = 0;
    s.reason = !success;
}

static void drive(const PhotoState *photo, float heading, float yaw,
                  uint16_t dt, uint32_t now)
{
    uint8_t mask = photo->mask;
    uint8_t at_corner = corner90(mask) && photo->pos * s.side > 0;
    uint32_t age = now - entered;
    const Mode3Params *p = &g_mode3;
    s.speed = p->O3_SPEED;
    s.steer = clamp(p->O3_KP * (mask ? photo->pos : last_side * 25) +
                    p->O3_KYAW * yaw, -p->O3_DIFF, p->O3_DIFF);
    s.pwm = p->O3_PWM;
    if (mask) {
        blank_ms = 0;
        if (photo->pos != 0) last_side = photo->pos > 0 ? 1 : -1;
    } else {
        blank_ms += dt;
    }

    switch (s.phase) {
    case MODE3_LINE:
        if (mask == 0 && (outer(previous) || blank_ms >= p->O3_GAP)) {
            s.side = last_side ? last_side : 1;
            s.corner = 0;
            enter(MODE3_SEARCH_BACK, heading, now);
        } else if (mask != 31 && (corner90(mask) ||
                   (photo->active == 2U && !narrow(mask))) &&
                   (!last_turn || now - last_turn >= p->O3_LOCK)) {
            first = seen = mask;
            corner_pending = corner90(mask);
            s.corner = 0;
            s.side = photo->pos ? last_side : 0;
            enter(MODE3_CANDIDATE, heading, now);
            s.speed = p->O3_CSPD;
            s.steer = 0;
        } else if (Mode3_StraightOffset(mask)) {
            s.speed *= p->O3_OFFSPD;
        }
        break;

    case MODE3_CANDIDATE: {
        seen |= mask;
        if (!corner_pending && corner90(mask)) {
            corner_pending = 1;
            s.side = last_side;
        }
        center_ms = !corner_pending && mask == 4U ? center_ms + dt : 0U;
        s.speed = p->O3_CSPD;
        if (!narrow(mask)) s.steer = 0;
        uint8_t next = MODE3_LINE;
        uint8_t exit = 0;
        if (seen == 31U) {
            exit = MODE3_CAND_CROSS;
        } else if (corner_pending) {
            /* Keep the corner direction through intermediate masks until the line ends. */
            if (!mask) {
                if ((first == 0x03U && previous == 0x01U) ||
                    (first == 0x18U && previous == 0x10U && seen == first)) {
                    next = MODE3_SEARCH_BACK;
                    exit = MODE3_CAND_OUTER;
                } else {
                    s.corner = 90;
                    s.reason = 0;
                    next = MODE3_BACK;
                    exit = MODE3_CAND_CONFIRMED;
                }
            }
        } else if (mask == 4U && center_ms >= p->O3_CHOLD) {
            exit = MODE3_CAND_CENTER;
        } else if (age >= p->O3_CWIN) {
            exit = MODE3_CAND_TIMEOUT;
            if (!mask) {
                next = MODE3_SEARCH_BACK;
                if (!s.side) s.side = last_side ? last_side : 1;
            }
        }
        if (exit) {
            s.candidate_bits = ((uint32_t)first << 24) | ((uint32_t)previous << 16) |
                               ((uint32_t)mask << 8) | seen;
            s.candidate_ms = age;
            s.candidate_exit = exit;
            enter(next, heading, now);
        }
        break;
    }

    case MODE3_SEARCH_BACK:
        if (age >= p->O3_LBMS) {
            if (narrow(mask)) finish_turn(1, 0, heading, now);
            else enter(MODE3_SEARCH, heading, now);
        }
        break;

    case MODE3_SEARCH:
        s.turn = (angle_at_entry - heading) * s.side;
        if (narrow(mask)) {
            finish_turn(1, 0, heading, now);
        } else if (s.turn >= p->O3_SANGLE) {
            s.corner = 120;
            enter(MODE3_TURN, heading, now);
        } else if (age >= p->O3_SMS) {
            s.side = -s.side;
            finish_turn(0, mask, heading, now);
        }
        break;

    case MODE3_RECOVER:
        s.speed = p->O3_RSPD;
        s.steer = s.side * p->O3_RDIFF;
        s.pwm = p->O3_RPWM;
        s.turn = (angle_at_entry - heading) * s.side;
        if (narrow(mask)) {
            s.reason = 0;
            enter(MODE3_LINE, heading, now);
        } else if (age >= p->O3_RMS || s.turn >= p->O3_RANGLE) {
            s.side = -s.side;
            enter(MODE3_RECOVER, heading, now);
        }
        break;

    case MODE3_BACK: {
        uint8_t reacquired = narrow(mask);
        if (at_corner) {
            enter(MODE3_TURN, heading, now);
        } else if (reacquired || age >= p->O390_BMS) {
            /* A normal line cancels the corner without anchoring the map. */
            finish_turn(reacquired, 0, heading, now);
            s.corner = reacquired ? 0U : 90U;
            s.reason = reacquired ? MODE3_BACK_FALSE : MODE3_BACK_TIMEOUT;
            ramped_speed = 0;
        }
        break;
    }

    case MODE3_TURN:
    case MODE3_TRIM: {
        const uint8_t right_angle = s.corner == 90;
        const float target = right_angle ? p->O390_ANG : p->O312_ANG;
        const float tmo = right_angle ? p->O390_TMO : p->O312_TMO;
        s.turn = (angle_at_entry - heading) * s.side;
        if (!right_angle && narrow(mask)) {
            finish_turn(1, mask, heading, now);
        } else if (age >= tmo || (!right_angle && s.turn >= target)) {
            finish_turn(0, mask, heading, now);
        } else if (s.phase == MODE3_TRIM || s.turn >= target) {
            s.phase = MODE3_TRIM;
            s.speed = s.steer = 0;
            s.pwm = p->O390_PWM;
            if (s.turn > target) {
                s.steer = -s.side * (s.pwm * 0.5f);
                break;
            }
            if (fabsf(yaw) > 12.0f) break;
            finish_turn(1, mask, heading, now);
        }
        break;
    }

    case MODE3_HOLD:
        s.speed = 0;
        s.steer = 0;
        break;
    default:
        break;
    }
    if (s.phase == MODE3_TURN || s.phase == MODE3_SEARCH) {
        s.speed = 0;
        s.pwm = s.phase == MODE3_SEARCH ? p->O3_SPWM :
                s.corner == 90 ? p->O390_PWM : p->O312_PWM;
        s.steer = s.side * s.pwm;
    } else if (s.phase == MODE3_BACK || s.phase == MODE3_SEARCH_BACK) {
        s.speed = s.phase == MODE3_BACK ? -p->O390_BACK : -p->O3_LBACK;
        s.steer = 0;
    }
    ramped_speed += p->O3_UP * ((float)dt * 0.1f);
    if (ramped_speed > s.speed) ramped_speed = s.speed;
    s.speed = ramped_speed;
    previous = mask;
}

__attribute__((noinline)) uint8_t Mode3_Step(const PhotoState *photo, float *x, float *y, float *heading,
                   float yaw, int16_t wheel_l, int16_t wheel_r, uint16_t dt, uint32_t now)
{
    if (!Mode3_IsOptical() || !photo) return 0;
    float wheel_speed = (float)((int32_t)wheel_l + wheel_r) * 0.5f;
    int32_t left_speed = wheel_l < 0 ? -(int32_t)wheel_l : wheel_l;
    int32_t right_speed = wheel_r < 0 ? -(int32_t)wheel_r : wheel_r;
    s.wheel_peak = (float)(left_speed > right_speed ? left_speed : right_speed);
    s.wheel_mean += 0.2f * (wheel_speed - s.wheel_mean);
    drive(photo, *heading, yaw, dt, now);
    const Mode3Params *p = &g_mode3;
    const TrackNode *a = &kOptical[s.segment];
    float across;
    float along = project(s.segment, *x, *y, &across);
    float heading_offset = reverse ? 180.0f : 0.0f;
    uint8_t last_seg = reverse ? 0U : LAST_SEG;
    uint8_t tracking = s.phase == MODE3_LINE;
    if (s.segment != last_seg) {
        uint8_t next_seg = reverse ? s.segment - 1U : s.segment + 1U;
        const TrackNode *next = &kOptical[next_seg];
        float next_err = angle_error(next->heading + heading_offset, *heading);
        float bend = angle_error(next->heading, a->heading);
        float remain = (float)a->length - along;
        uint8_t match_turn = turned && (bend * s.side < 0.0f) &&
                             fabsf(next_err) <= p->P3_HEADING;
        if (match_turn && fabsf(remain) <= p->P3_ANCHOR &&
            fabsf(across) <= p->P3_ANCHOR) {
            const TrackNode *joint = reverse ? a : next;
            *x += p->P3_FIX * (joint->x - *x);
            *y += p->P3_FIX * (joint->y - *y);
            s.segment = next_seg;
        } else if (tracking && remain <= 0 && fabsf(next_err) <= p->P3_HEADING &&
                   fabsf(across) <= p->P3_ANCHOR) {
            s.segment = next_seg;
        }
        turned = 0;
    }
    a = &kOptical[s.segment];
    along = project(s.segment, *x, *y, &across);
    float h_err = angle_error(a->heading + heading_offset, *heading);
    if (tracking && narrow(photo->mask) && fabsf(h_err) <= p->P3_HEADING) {
        const TrackNode *b = a + 1;
        float corr = clamp(p->P3_LAT * ((float)photo->pos * 0.25f - across), -5, 5);
        if (reverse) corr = -corr;
        *x -= corr * (float)(b->y - a->y) / a->length;
        *y += corr * (float)(b->x - a->x) / a->length;
        if (photo->mask == 4U) {
            if (p->O3_HKP != 0.0f && fabsf(h_err) > 5.0f && fabsf(across) <= p->P3_LATMAX) {
                /* Heading grows for left turns; positive steering turns right. */
                s.steer = clamp(s.steer - p->O3_HKP * h_err, -p->O3_DIFF, p->O3_DIFF);
            } else {
                *heading += Mode3_WrapDegrees(p->P3_YAW * h_err);
            }
        }
    }
    s.lateral = across;
    s.heading_error = h_err;
    if (start_optical && left_optical && s.segment == start_segment &&
        along >= start_along && tracking && fabsf(h_err) <= p->P3_HEADING) {
        at_finish = 1;
    }
    if (s.segment != last_seg) return 0;

    s.to_handoff = (float)a->length - along;
    uint8_t confident = tracking && narrow(photo->mask) &&
                       fabsf(across) <= p->P3_LATMAX &&
                       fabsf(h_err) <= p->P3_HDOFF &&
                       s.to_handoff <= p->P3_EDGE && s.to_handoff >= -p->P3_OVER;
    s.stable_ms = confident ? s.stable_ms + dt : 0U;
    if (s.to_handoff <= 0 && confident && s.stable_ms >= p->P3_HOLD) {
        s.phase = MODE3_HYBRID;
        s.reason = 0;
        left_optical = 1;
        s.reset_speed = 1;
        return 1;
    }
    if (s.to_handoff <= 0 && !edge_pending) {
        edge_since = now;
        edge_pending = 1;
    }
    if (edge_pending && (s.to_handoff < -p->P3_OVER || now - edge_since >= p->P3_WAIT)) {
        enter(MODE3_HOLD, *heading, now);
        s.speed = s.steer = 0;
        s.reason = 2;
    }
    return 0;
}
