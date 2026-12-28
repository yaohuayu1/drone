#ifndef FLIGHT_VERTICAL_H
#define FLIGHT_VERTICAL_H

#include <stdint.h>

// Bench starting values. Units: mm, s, and timer compare counts (0..700).
#define V_UP_MM_S         400.0f
#define V_DOWN_MM_S       250.0f
#define V_NEAR_MM_S       100.0f
#define V_CEILING_MM     1700.0f
#define V_CAPTURE_MIN_MM  220.0f
#define V_NEUTRAL_BAND     20.0f
#define V_BRAKE_P           0.12f
#define V_CAPTURE_FRAMES    3U
#define V_LAND_MM          80.0f
#define V_HEIGHT_P          1.4f
#define V_SPEED_P           0.080f
#define V_SPEED_I           0.055f
#define V_MAX_CORRECTION   80.0f
#define V_MANUAL_MAX      550.0f
#define V_MANUAL_RISE     140.0f
#define V_MANUAL_UP_MM_S  300.0f
#define V_AIR_MM          100.0f
#define V_ASSUMED_HOVER   450.0f
#define V_ABORT_STICK     120
// Bottom-stick landing only. Keep pilot-requested descent limits unchanged.
#define V_LAND_FAST_MM_S  300.0f
#define V_LAND_SLOW_MM_S   85.0f
// Start tapering at ~738 mm. The final power rundown still needs V_LAND_MM.
#define V_LAND_TAPER        0.45f
#define V_APPROACH_MM     350.0f
#define V_SOFT_MM         250.0f
#define V_SOFT_EXIT_MM    (V_SOFT_MM + 10.0f)
// Continuous collective reduction from 25 cm to the confirmed final rundown.
#define V_SOFT_FALL_PWM_S  60.0f
#define V_SOFT_MIN_PWM_S    1.0f
#define V_SOFT_RESERVE_PWM (V_SOFT_MIN_PWM_S * (V_SOFT_MM - V_LAND_MM) / V_LAND_SLOW_MM_S)
#define V_SOFT_SLOW_ERR    15.0f
#define V_LAND_BRAKE_ERR   35.0f
#define V_LAND_BIAS_MAX    24.0f
#define V_TRIM_WINDOW_S     0.40f
#define V_LAND_OVERSPEED   65.0f
#define V_SETTLED_FRAMES    8U
#define V_LAND_BIAS_RATE    8.0f
#define V_TRIM_ZONE_MM    260.0f
#define V_TRIM_MAX         55.0f
#define V_TRIM_RATE        12.0f

typedef enum { V_MANUAL, V_ACQUIRE, V_HOLD, V_FLARE, V_RETURN, V_LAND } VerticalPhase;
typedef struct {
    volatile VerticalPhase phase;
    float pwm, hover, correction;
    float height_mm, target_mm, speed_mm_s, command_mm_s;
    float prev_mm, integral, rate, anchor_mm, anchor_pwm, rundown_s;
    float powered_s, manual_bias, landing_trim;
    float window_s, window_mm, window_goal_mm;
    float settled_pwm, landing_bias;
    float motor_pwm, support_pwm, approach_mm_s, accel_bias_g;
    uint16_t entry_stick;
    volatile uint8_t airborne;
    uint8_t good, elevated, calibrated, bottom_latched;
    uint8_t stable, near_count, valid_run, settled, soft_landing;
} VerticalControl;

extern VerticalControl vertical;
extern uint16_t fix_height;

void vertical_reset(void);
void vertical_begin(void);
uint8_t vertical_capture(int16_t stick);
void vertical_release(void);
void vertical_missed(void);
void vertical_range_lost(void);
uint8_t vertical_sample(uint16_t distance, float cosine, float accel_g,
                        float dt, int16_t stick);
// Returns 1 only after a completed power rundown. Caller must disarm.
uint8_t vertical_step(int16_t stick, float dt);

#endif
