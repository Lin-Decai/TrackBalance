#ifndef SEGMENTED_TRACK_H
#define SEGMENTED_TRACK_H

#include "photoelectric.h"
#include <stdint.h>

/* R keeps the offsets of retired parameters in older Flash records. */

#define MODE3_PARAMS(P, R) \
    P(H3_CPM, 3.41f, M3_POS) \
    P(H3_OSCALE, 0.456f, M3_MAG) \
    P(H3_TRACK, 210, M3_MAG) \
    P(H3_LD, 200, M3_POS) \
    P(H3_KFF, 4, M3_SIGNED) \
    P(H3_ALAT, 80, M3_MAG) \
    P(H3_MIN, 3, M3_MAG) \
    P(H3_KYAW, 0.06f, M3_SIGNED) \
    P(H3_KPOS, 0.05f, M3_SIGNED) \
    P(H3_KPD, 0.02f, M3_SIGNED) \
    P(H3_CSPD, 0.55f, M3_MAG) \
    P(H3_CPK, 0.05f, M3_SIGNED) \
    P(H3_KPOSE, 0.1f, M3_SIGNED) \
    P(H3_SPEED, 5, M3_MAG) \
    P(H3_KHD, 0.15f, M3_SIGNED) \
    P(H3_DIF, 1.8f, M3_MAG) \
    P(H3_RAMP, 600, M3_MS) \
    P(H3_UP, 0.12f, M3_MAG) \
    P(H3_DN, 0.25f, M3_MAG) \
    P(O3_SPEED, 1, M3_MAG) \
    P(O3_KP, 0.4f, M3_SIGNED) \
    P(O3_KYAW, 0.04f, M3_SIGNED) \
    P(O3_DIFF, 7, M3_MAG) \
    P(O3_PWM, 40, M3_PWM) \
    P(O3_CSPD, 0.5f, M3_MAG) \
    R(O390_LIMIT, 50, M3_MAG) \
    P(O3_CWIN, 280, M3_MS) \
    P(O3_CHOLD, 40, M3_MS) \
    P(O3_GAP, 120, M3_MS) \
    P(O3_LBACK, 2, M3_MAG) \
    P(O3_LBMS, 250, M3_MS) \
    P(O3_SPWM, 80, M3_PWM) \
    P(O3_SANGLE, 25, M3_MAG) \
    P(O3_SMS, 2500, M3_MS) \
    P(O3_RSPD, 0.3f, M3_MAG) \
    P(O3_RDIFF, 2.5f, M3_MAG) \
    P(O3_RPWM, 20, M3_PWM) \
    P(O3_RANGLE, 35, M3_MAG) \
    P(O3_RMS, 2200, M3_MS) \
    P(O3_HKP, 10, M3_SIGNED) \
    P(O3_OFFSPD, 0.5f, M3_MAG) \
    P(O3_LOCK, 240, M3_MS) \
    MODE3_TURN_PARAMS(P, R, O390, 70, 110, 4, 75) \
    MODE3_TURN_PARAMS(P, R, O312, 25, 100, 3.5f, 80) \
    P(P3_CPM, 3.41f, M3_POS) \
    P(P3_OSCALE, 0.50f, M3_MAG) \
    P(P3_LAT, 0.15f, M3_SIGNED) \
    P(P3_YAW, 0.015f, M3_SIGNED) \
    P(P3_FIX, 0.65f, M3_SIGNED) \
    P(P3_ANCHOR, 180, M3_MAG) \
    P(P3_HEADING, 32, M3_MAG) \
    P(P3_HDOFF, 25, M3_MAG) \
    P(P3_EDGE, 60, M3_MAG) \
    P(P3_LATMAX, 35, M3_MAG) \
    P(P3_HOLD, 80, M3_MS) \
    P(P3_OVER, 120, M3_MAG) \
    P(P3_WAIT, 2200, M3_MS) \
    P(O3_UP, 0.04f, M3_MAG) \
    P(O3_I, 0.6f, M3_MAG) \
    R(O3_STOP, 1.2f, M3_MAG) \
    P(H3_CTHOLD, 300, M3_MS) \
    P(H3_CTPWM, 45, M3_PWM) \
    P(O3_OVR, 1, M3_MAG) \
    P(H3_PREMM, 400, M3_MAG) \
    P(H3_PRESPD, 1, M3_MAG) \
    R(O3_BI, 1.2f, M3_MAG) \
    P(O390_ANG, 70, M3_MAG) \
    P(O312_ANG, 60, M3_MAG) \
    P(O390_BACK, 4, M3_MAG) \
    P(O390_BMS, 30000, M3_MS)

#define MODE3_TURN_PARAMS(P, R, n, min, max, diff, pwm) \
    R(n##_WAIT, 200, M3_MAG) \
    R(n##_SPD, 0, M3_MAG) \
    R(n##_DIFF, diff, M3_MAG) \
    P(n##_PWM, pwm, M3_PWM) \
    R(n##_MIN, min, M3_MAG) \
    R(n##_MAX, max, M3_MAG) \
    R(n##_HOLD, 30, M3_MAG) \
    P(n##_TMO, 3500, M3_MS)

typedef struct {
#define P(name, value, kind) float name;
    MODE3_PARAMS(P, P)
#undef P
} Mode3Params;

#define MODE3_M02_M01_QUARTER_WP 27U
#define MODE3_M27_M28_MID_WP 187U

extern Mode3Params g_mode3;

enum { MODE3_HYBRID, MODE3_LINE, MODE3_CANDIDATE, MODE3_SEARCH,
       MODE3_SEARCH_BACK, MODE3_TURN, MODE3_TRIM, MODE3_RECOVER, MODE3_HOLD, MODE3_BACK };

enum { MODE3_BACK_TIMEOUT = 4, MODE3_BACK_FALSE };
enum { MODE3_CAND_CROSS = 1, MODE3_CAND_CENTER, MODE3_CAND_OUTER, MODE3_CAND_TIMEOUT,
       MODE3_CAND_CONFIRMED };

typedef struct {
    float speed;
    float steer;
    float pwm;
    float turn;
    float to_handoff;
    float lateral;
    float heading_error;
    float wheel_mean;
    float wheel_peak;
    float pitch_rate;
    uint32_t candidate_bits;
    uint32_t candidate_ms;
    uint32_t stable_ms;
    uint8_t phase;
    uint8_t segment;
    uint8_t corner;
    int8_t side;
    uint8_t reason;
    uint8_t candidate_exit;
    uint8_t reset_speed;
} Mode3Status;

static inline uint8_t Mode3_StraightOffset(uint8_t mask)
{
    return mask == 2U || mask == 6U || mask == 8U || mask == 12U;
}

void Mode3_Defaults(void);
float Mode3_WrapDegrees(float angle);
void Mode3_Reset(void);
uint8_t Mode3_Start(uint16_t map_seg, float x, float y, uint8_t reverse);
void Mode3_EnterOptical(float heading);
uint8_t Mode3_IsOptical(void);
void Mode3_SetPitchRate(float rate_dps);
uint8_t Mode3_Step(const PhotoState *photo, float *x, float *y, float *heading,
                   float yaw_rate, int16_t wheel_l, int16_t wheel_r, uint16_t dt, uint32_t now);
uint8_t Mode3_AtOpticalFinish(void);
uint8_t Mode3_StartedOptical(void);
uint8_t Mode3_TakeSpeedReset(void);
const Mode3Status *Mode3_Get(void);
#endif
