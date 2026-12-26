#include "vertical.h"
#include "Si24R1.h"
#include <string.h>
#include <math.h>

VerticalControl vertical;
uint16_t fix_height;

static float clampf_v(float x, float lo, float hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

static float approach(float now, float target, float step)
{
    return now + clampf_v(target - now, -step, step);
}

static float manual_pwm(int16_t stick)
{
    // Keep the familiar hover region. Only compress the top half.
    if (stick < THR_MOTOR_START) return 0.0f;
    if (stick <= 500) return (float)stick;
    return 500.0f + (stick - 500) * ((V_MANUAL_MAX - 500.0f) / 500.0f);
}

void vertical_reset(void)
{
    memset(&vertical, 0, sizeof vertical);
    fix_height = 0;
}

void vertical_begin(void)
{
    if (vertical.phase == V_MANUAL)
    {
        vertical.stable = 0;
        vertical.phase = V_ACQUIRE;
    }
}

static void reset_landing_window(VerticalControl *v)
{
    v->window_mm = v->window_goal_mm = v->window_s = 0.0f;
}

// Preserve the observation history across mode changes, never across disarm.
void vertical_release(void)
{
    VerticalControl *v = &vertical;
    fix_height = 0;
    v->stable = v->near_count = v->settled = v->soft_landing = 0;
    v->landing_bias = 0.0f;
    reset_landing_window(v);
    v->landing_trim = 0.0f;
    v->rate = v->command_mm_s = 0.0f;
    if (v->phase == V_ACQUIRE) v->phase = V_MANUAL;
    if (v->phase == V_HOLD || v->phase == V_LAND)
    {
        v->rundown_s = 0.0f;
        v->phase = V_RETURN;
    }
}

void vertical_missed(void)
{
    vertical.stable = vertical.near_count = vertical.elevated = 0;
    vertical.valid_run = vertical.settled = 0;
    reset_landing_window(&vertical);
}

void vertical_range_lost(void)
{
    VerticalControl *v = &vertical;
    // Losing a climb limit at full stick must not release all the remaining
    // power. Keep the same handover protection as a lost assisted range.
    if (v->good && v->airborne && v->hover > 0.0f &&
        (v->phase == V_MANUAL || v->phase == V_ACQUIRE))
    {
        v->hover = clampf_v(v->hover + v->manual_bias, 350.0f, 550.0f);
        v->manual_bias = v->rundown_s = 0.0f;
        v->phase = V_RETURN;
    }
    vertical_missed();
    v->good = 0;
    v->speed_mm_s = 0.0f;
    if (v->phase == V_HOLD || v->phase == V_LAND)
        vertical_release();
}

static void observe_airborne(VerticalControl *v, float mm)
{
    if (v->pwm >= 350.0f &&
        ((mm >= V_AIR_MM && v->height_mm >= V_AIR_MM) ||
         (mm >= 50.0f && v->speed_mm_s >= 100.0f)))
    {
        if (v->elevated < 3) ++v->elevated;
        if (v->elevated >= 3)
        {
            v->airborne = 1;
            // Only a starting estimate until steady hover has been observed.
            if (v->hover == 0.0f)
                v->hover = clampf_v(v->pwm - (v->speed_mm_s >= 100.0f ? 50.0f : 0.0f),
                                    350.0f, 500.0f);
        }
    }
    else v->elevated = 0;
}

static void learn_hover(float mm, int16_t stick)
{
    VerticalControl *v = &vertical;
    // Estimate hover only from a steady manual input and several fresh frames.
    if (mm < V_CAPTURE_MIN_MM || mm > V_CEILING_MM ||
        stick < 350 || stick > 550 || fabsf(manual_pwm(stick) - v->pwm) > 8.0f)
    {
        v->stable = 0;
        return;
    }
    if (!v->stable || fabsf(mm - v->anchor_mm) > 18.0f ||
        fabsf(v->pwm - v->anchor_pwm) > 12.0f)
    {
        v->anchor_mm = mm;
        v->anchor_pwm = v->pwm;
        v->stable = 1;
        return;
    }
    if (v->stable < 7) ++v->stable;
    if (v->stable < 7 || fabsf(v->speed_mm_s) > 75.0f) return;
    v->hover = v->pwm;
    v->calibrated = 1;
    v->manual_bias = 0.0f;
}

// The existing observer already has velocity and a hover estimate. A moving
// aircraft must brake immediately, without learning climb PWM as hover.
uint8_t vertical_capture(int16_t stick)
{
    VerticalControl *v = &vertical;
    float base, brake;
    if ((v->phase != V_ACQUIRE && v->phase != V_RETURN) ||
        v->valid_run < V_CAPTURE_FRAMES || !v->airborne || v->hover <= 0.0f ||
        v->pwm < 300.0f || v->bottom_latched || v->rundown_s > 0.0f ||
        stick < THR_MOTOR_START || stick > 1000 ||
        v->prev_mm < V_CAPTURE_MIN_MM || v->prev_mm > V_CEILING_MM)
        return 0;

    base = v->hover + v->manual_bias;
    if (!v->calibrated)
        base = clampf_v(base, v->pwm - 15.0f, v->pwm + 15.0f);
    v->hover = clampf_v(base, 350.0f, 550.0f);
    v->manual_bias = v->integral = v->rate = v->command_mm_s = 0.0f;
    v->settled = 0;
    v->entry_stick = (uint16_t)stick;
    v->target_mm = v->height_mm = v->prev_mm;
    fix_height = (uint16_t)(v->target_mm + 0.5f);
    brake = -V_BRAKE_P * v->speed_mm_s;
    v->correction = clampf_v(brake, -V_MAX_CORRECTION, V_MAX_CORRECTION);
    v->phase = V_HOLD;
    return 1;
}

static float stick_rate(const VerticalControl *v, int16_t stick)
{
    // Use only the latched stick as neutral. Near either rail a minimum
    // span prevents a few counts of motion from commanding full speed.
    float delta = (float)stick - v->entry_stick;
    if (delta > V_NEUTRAL_BAND)
        return V_UP_MM_S * (delta - V_NEUTRAL_BAND) /
               clampf_v(1000.0f - v->entry_stick - V_NEUTRAL_BAND, 150.0f, 1000.0f);
    if (delta < -V_NEUTRAL_BAND)
        return V_DOWN_MM_S * (delta + V_NEUTRAL_BAND) /
               clampf_v(v->entry_stick - V_NEUTRAL_BAND, 150.0f, 1000.0f);
    return 0.0f;
}

static float descent_limit(float mm)
{
    return clampf_v((mm - 160.0f) * 0.8f, V_NEAR_MM_S, V_DOWN_MM_S);
}

// Upper and lower envelopes for manual collective. A steady stick within
// the envelopes still commands PWM. Integrate only while limiting a climb.
static float manual_limit(VerticalControl *v, float target, float dt)
{
    float up, ceiling, floor, error;
    if (!v->airborne || v->good < 3 || v->hover <= 0.0f) return target;
    up = clampf_v((V_CEILING_MM - v->height_mm) * 1.5f, 0.0f, V_MANUAL_UP_MM_S);
    error = up - v->speed_mm_s;
    ceiling = v->hover + v->manual_bias + 0.11f * error;
    // Follow a slow initial spool-up until the first sign of climbing.
    if (!v->calibrated && fabsf(v->speed_mm_s) < 60.0f && up == V_MANUAL_UP_MM_S &&
        v->pwm > v->hover && v->pwm < 500.0f && target >= v->pwm)
        v->hover = v->pwm;
    if (target >= ceiling && (error < 0.0f || v->pwm >= ceiling - 2.0f))
        v->manual_bias = clampf_v(v->manual_bias + 0.10f * error * dt, -75.0f, 75.0f);
    else if (v->manual_bias > 0.0f)
        v->manual_bias = approach(v->manual_bias, 0.0f, 20.0f * dt);
    // Catch a rapid pull through the lower stick range before bottom.
    floor = v->hover + v->manual_bias - 0.10f * (descent_limit(v->height_mm) + v->speed_mm_s);
    floor = clampf_v(floor, v->hover - 115.0f, v->hover + 90.0f);
    if (v->speed_mm_s >= -50.0f && floor > v->pwm) floor = v->pwm;
    if (floor > V_MANUAL_MAX) floor = V_MANUAL_MAX;
    ceiling = clampf_v(ceiling, floor, V_MANUAL_MAX);
    return clampf_v(target, floor, ceiling);
}

// A settled hold may need a persistent height correction even with the
// integral at its limit. Remember the actual collective before switching
// to rate control. Never learn a transient climb or a braking boost.
static void observe_hold_pwm(VerticalControl *v)
{
    if (v->valid_run < V_CAPTURE_FRAMES || v->rate != 0.0f ||
        fabsf(v->speed_mm_s) > 75.0f ||
        (v->settled && fabsf(v->pwm - v->settled_pwm) > 12.0f))
    {
        v->settled = 0;
        return;
    }
    if (!v->settled) v->settled_pwm = v->pwm;
    else v->settled_pwm += 0.2f * (v->pwm - v->settled_pwm);
    if (v->settled < V_SETTLED_FRAMES) ++v->settled;
}

static float landing_limit(float mm)
{
    return clampf_v(V_LAND_SLOW_MM_S + V_LAND_TAPER * (mm - V_TRIM_ZONE_MM),
                    V_LAND_SLOW_MM_S, V_LAND_FAST_MM_S);
}

// Require sustained slow progress on fresh data. The smaller airborne
// allowance also covers the region just above the ground-effect zone.
static void trim_landing(VerticalControl *v, float dt)
{
    float requested = -v->command_mm_s;
    // Keep a small exit margin once trim is active. Otherwise range
    // noise can keep removing the trim at 260 mm before the glide starts.
    float zone = V_TRIM_ZONE_MM + (v->landing_trim > 0.0f ? 10.0f : 0.0f);
    uint8_t near_floor = v->height_mm <= zone && v->prev_mm <= zone;
    float excess = -v->speed_mm_s - requested;
    // A slowing target in the taper creates brief tracking lag. Keep
    // braking, but avoid treating that lag as a persistent thrust deficit.
    float learn_at = (requested < V_LAND_FAST_MM_S && !near_floor) ?
                     V_LAND_OVERSPEED + 20.0f : V_LAND_OVERSPEED;

    if (v->valid_run < V_CAPTURE_FRAMES)
    {
        reset_landing_window(v);
        return;
    }
    // Undo ground compensation first, then recover underestimated hover.
    if (excess > V_LAND_BRAKE_ERR || (!near_floor && v->landing_trim > 0.0f))
    {
        reset_landing_window(v);
        if (v->landing_trim > 0.0f)
            v->landing_trim = approach(v->landing_trim, 0.0f, 35.0f * dt);
        else if (excess > learn_at)
            v->landing_bias = clampf_v(v->landing_bias +
                clampf_v((excess - learn_at) * 0.45f, 0.0f, 45.0f) * dt,
                -V_LAND_BIAS_MAX, V_LAND_BIAS_MAX);
        return;
    }
    // Count slow progress even during the initial ramp. Near the floor,
    // avoid compounding the braking of a climb with ground compensation.
    if (near_floor && v->speed_mm_s > 75.0f)
    {
        reset_landing_window(v);
        return;
    }
    // First observation is the start, not a full interval of progress.
    if (v->window_mm == 0.0f)
    {
        v->window_mm = v->height_mm;
        return;
    }
    // Compare against the distance actually commanded during this window.
    // The first few frames and the near-ground taper run at different rates.
    v->window_goal_mm += requested * dt;
    v->window_s += dt;
    if (v->window_s >= V_TRIM_WINDOW_S)
    {
        // Give the PI loop time to respond unless already near its limit.
        float fraction = near_floor || v->integral <= -24.0f ? 0.70f : 0.40f;
        if (v->window_mm - v->height_mm < fraction * v->window_goal_mm &&
            v->speed_mm_s > -(fraction + 0.10f) * requested)
        {
            if (near_floor && v->landing_trim < V_TRIM_MAX)
                v->landing_trim = clampf_v(v->landing_trim + V_TRIM_RATE * v->window_s, 0.0f, V_TRIM_MAX);
            else
                v->landing_bias = clampf_v(v->landing_bias - V_LAND_BIAS_RATE * v->window_s,
                                           -V_LAND_BIAS_MAX, V_LAND_BIAS_MAX);
        }
        reset_landing_window(v);
    }
}

static float ramp_rate(float rate, float desired, float dt)
{
    return approach(rate, desired, 1000.0f * dt);
}

static float landing_correction(const VerticalControl *v, float error)
{
    float out = V_SPEED_P * error + v->integral + (v->landing_bias - v->landing_trim);
    // This is a request only. landing_pwm rejects any rise in the final glide.
    if (error > V_LAND_OVERSPEED) out += 0.06f * (error - V_LAND_OVERSPEED);
    return clampf_v(out, -V_MAX_CORRECTION - v->landing_trim, V_MAX_CORRECTION);
}

static void begin_landing(VerticalControl *v, float dt)
{
    float limit = landing_limit(v->height_mm);
    float error;
    // A settled hold improves the hover estimate but never gates landing.
    v->landing_bias = 0.0f;
    if (v->phase == V_HOLD && v->settled >= V_SETTLED_FRAMES)
        v->landing_bias = clampf_v(v->settled_pwm - (v->hover + v->integral),
                                   -V_LAND_BIAS_MAX, V_LAND_BIAS_MAX);
    v->settled = 0;
    if (v->phase != V_HOLD)
    {
        v->hover = clampf_v(v->hover + v->manual_bias, 350.0f, 550.0f);
        v->manual_bias = v->integral = 0.0f;
    }
    // Carry a descent through the switch. Never inherit a climb, an old
    // altitude error, or a sink rate above the current near-ground limit.
    v->rate = clampf_v(v->speed_mm_s, -limit, 0.0f);
    v->rate = ramp_rate(v->rate, -limit, dt);
    v->command_mm_s = v->rate;
    reset_landing_window(v);
    v->landing_trim = 0.0f;
    error = v->command_mm_s - v->speed_mm_s;
    v->correction = landing_correction(v, error);
    // Avoid an entry boost for an in-range descent. Preserve both the
    // correction floor and the overspeed brake if thrust is already low.
    if (error <= 0.0f)
        v->correction = clampf_v(v->pwm - v->hover, -V_MAX_CORRECTION, v->correction);
    v->rundown_s = 0.0f;
    v->target_mm = v->height_mm;
    v->stable = v->near_count = v->soft_landing = 0;
    v->phase = V_LAND;
}

// Estimate the collective needed for level flight from the lagged motor
// command and vertical acceleration. Correct slow IMU drift using the
// range-anchored change in vertical velocity. Only used during landing.
static void observe_landing(VerticalControl *v, float accel_g, float dv,
                            float speed_change, float dt)
{
    float load = 1.0f;
    v->motor_pwm += dt / (0.050f + dt) * (v->pwm - v->motor_pwm);
    if (accel_g > 0.8f && accel_g < 1.2f)
        load = accel_g - v->accel_bias_g;
    v->support_pwm += dt / (0.070f + dt) * (v->motor_pwm / load - v->support_pwm);
    v->accel_bias_g = clampf_v(v->accel_bias_g +
        ((dv - speed_change) / 9810.0f - dt * v->accel_bias_g) / (0.35f + dt),
        -0.03f, 0.03f);
    v->approach_mm_s += dt / (0.050f + dt) * (v->speed_mm_s - v->approach_mm_s);
}

uint8_t vertical_sample(uint16_t distance, float cosine, float accel_g,
                        float dt, int16_t stick)
{
    VerticalControl *v = &vertical;
    float mm, dv, alpha, measured, desired, up, down, error, step, out, gain;
    float speed_change;
    if (distance < 40 || distance > 2000 || !(cosine >= 0.90f && cosine <= 1.01f))
        return 0;
    mm = distance * cosine;
    if (!v->good)
    {
        v->prev_mm = v->height_mm = mm;
        v->motor_pwm = v->support_pwm = v->pwm;
        v->approach_mm_s = v->accel_bias_g = 0.0f;
        v->speed_mm_s = 0.0f;
        dt = 0.024f;
    }
    else if (!(dt >= 0.010f && dt <= 0.072f)) return 0;
    // A discontinuity may be an obstacle or a bad reading. Do not integrate it.
    if (fabsf(mm - v->prev_mm) > 30.0f + 1800.0f * dt) return 0;
    measured = (mm - v->prev_mm) / dt;
    v->prev_mm = mm;
    // Bounded short-term acceleration prediction. Each laser frame anchors
    // velocity, avoiding open-loop integration of IMU bias during a dropout.
    dv = (accel_g >= 0.5f && accel_g <= 1.5f) ?
         clampf_v((accel_g - 1.0f) * 9810.0f, -2000.0f, 2000.0f) * dt : 0.0f;
    alpha = dt / (0.09f + dt);
    speed_change = alpha * (measured - v->speed_mm_s) + (1.0f - alpha) * 0.45f * dv;
    v->speed_mm_s += speed_change;
    observe_landing(v, accel_g, dv, speed_change, dt);
    v->height_mm += dt / (0.045f + dt) * (mm - v->height_mm);

    if (v->good < 3) ++v->good;
    if (v->valid_run < V_CAPTURE_FRAMES) ++v->valid_run;
    observe_airborne(v, mm);
    if (v->phase == V_MANUAL || v->phase == V_ACQUIRE)
    {
        if (v->phase == V_MANUAL) learn_hover(mm, stick);
        return 1;
    }
    if (v->phase != V_HOLD && v->phase != V_LAND) return 1;

    // Four consecutive low readings at low speed, already in the no-rise
    // phase. While descending the measured support estimate may be higher
    // than the learned hover after an early pull. Never use time alone.
    if (v->phase == V_LAND && stick < V_ABORT_STICK &&
        mm <= V_LAND_MM && v->height_mm <= V_LAND_MM &&
        v->speed_mm_s > -180.0f && v->speed_mm_s < 55.0f &&
        v->soft_landing &&
        (v->pwm <= v->hover + v->integral + v->landing_bias - v->landing_trim + 4.0f ||
         (v->speed_mm_s < -15.0f && v->pwm <= v->support_pwm + 4.0f &&
          v->pwm <= v->hover + V_LAND_BIAS_MAX + 4.0f)))
    {
        if (++v->near_count >= 4)
        {
            v->soft_landing = 0;
            v->phase = V_FLARE;
            fix_height = 0;
            return 1;
        }
    }
    else v->near_count = 0;

    // The applied PWM belongs to the previous stick sample. Observe it
    // before a bottom command on this same frame changes the requested rate.
    if (v->phase == V_HOLD)
    {
        observe_hold_pwm(v);
        // vertical_step handles bottom stick in this same cycle. Do not
        // integrate one last hold command if the radio and laser coincide.
        if (stick < THR_MOTOR_START) return 1;
    }
    desired = v->phase == V_LAND ? -V_LAND_FAST_MM_S : stick_rate(v, stick);
    up = clampf_v((V_CEILING_MM - v->height_mm) * 1.5f, 0.0f, V_UP_MM_S);
    down = v->phase == V_LAND ? landing_limit(v->height_mm) : descent_limit(v->height_mm);
    desired = clampf_v(desired, -down, up);
    // Centre brakes immediately. A new climb/descent command is ramped.
    if (desired == 0.0f || desired * v->rate < 0.0f)
    {
        if (v->rate != 0.0f) v->target_mm = v->height_mm;
        v->rate = 0.0f;
    }
    v->rate = ramp_rate(v->rate, desired, dt);
    v->rate = clampf_v(v->rate, -down, up);
    v->target_mm += v->rate * dt;
    // Limit target lead only during an intentional move. At neutral even
    // a large overshoot must not drag the reference along with the vehicle.
    if (v->rate != 0.0f)
        v->target_mm = clampf_v(v->target_mm, v->height_mm - 100.0f, v->height_mm + 100.0f);
    v->target_mm = clampf_v(v->target_mm, 40.0f, V_CEILING_MM);
    fix_height = (uint16_t)(v->target_mm + 0.5f);

    // Height P for hold only. Landing tracks the descent rate directly,
    // otherwise a lagging target above the aircraft can brake it to a stop.
    v->command_mm_s = v->phase == V_LAND ? v->rate :
        clampf_v(v->rate + V_HEIGHT_P * (v->target_mm - v->height_mm), -down, up);
    gain = v->phase == V_HOLD && desired == 0.0f ? V_BRAKE_P : V_SPEED_P;
    error = v->command_mm_s - v->speed_mm_s;
    step = V_SPEED_I * error * dt;
    // Do not accumulate a downward bias while braking a climb. Near the
    // floor this would add to landing trim after the aircraft reverses.
    if (v->phase == V_LAND && (v->rate > -down || v->height_mm <= V_TRIM_ZONE_MM) &&
        v->speed_mm_s > 75.0f && v->integral <= 0.0f)
        step = 0.0f;
    out = gain * error + v->integral;
    if (!((out >= V_MAX_CORRECTION && step > 0.0f) ||
          (out <= -V_MAX_CORRECTION && step < 0.0f)))
        v->integral = clampf_v(v->integral + step, -28.0f, 28.0f);
    if (v->phase == V_LAND)
    {
        trim_landing(v, dt);
        v->correction = landing_correction(v, error);
    }
    else
        v->correction = clampf_v(gain * error + v->integral, -V_MAX_CORRECTION, V_MAX_CORRECTION);
    return 1;
}

// Enter on the first valid crossing by either range signal so the filter
// lag cannot delay the no-rise rule. Require both above 260 mm to leave.
static void landing_pwm(VerticalControl *v, float target, float dt)
{
    float slope, lower, error = v->command_mm_s - v->speed_mm_s;
    if (v->height_mm <= V_SOFT_MM || v->prev_mm <= V_SOFT_MM)
        v->soft_landing = 1;
    else if (v->valid_run && v->height_mm > V_SOFT_EXIT_MM && v->prev_mm > V_SOFT_EXIT_MM)
        v->soft_landing = 0;

    if (!v->soft_landing)
    {
        // Only above 25 cm: avoid starting the glide with too little
        // power to support the aircraft. Blend in the floor over 35-26 cm.
        if (v->valid_run && v->height_mm < V_APPROACH_MM &&
            v->support_pwm > v->hover - 30.0f && v->approach_mm_s < -40.0f)
        {
            float weight = clampf_v((V_APPROACH_MM - v->height_mm) /
                                    (V_APPROACH_MM - V_SOFT_EXIT_MM), 0.0f, 1.0f);
            // Allow for the minimum reduction over the remaining 25 to 8 cm.
            float floor_pwm = v->support_pwm + V_SOFT_RESERVE_PWM + V_SPEED_P *
                clampf_v(-v->approach_mm_s - V_LAND_SLOW_MM_S, -45.0f, 120.0f);
            target += weight * clampf_v(floor_pwm - target, 0.0f, 22.0f);
            if (target > v->hover + V_MAX_CORRECTION) target = v->hover + V_MAX_CORRECTION;
        }
        v->pwm = approach(v->pwm, target, 600.0f * dt);
        return;
    }

    // Keep reducing even at or above the desired descent speed, or on a
    // missed frame. Only a slow descent can call for a steeper ramp.
    slope = V_SOFT_MIN_PWM_S;
    if (v->valid_run && error < -V_SOFT_SLOW_ERR)
        slope = clampf_v((v->pwm - v->support_pwm + 2.0f) * 10.0f,
                         V_SOFT_MIN_PWM_S, V_SOFT_FALL_PWM_S);

    // A stuck range above 80 mm must not run the motors down to zero.
    // Respect the existing landing correction limit without ever adding power.
    lower = v->hover - V_MAX_CORRECTION - V_TRIM_MAX;
    if (v->pwm > lower)
        v->pwm = approach(v->pwm, lower, slope * dt);
}

uint8_t vertical_step(int16_t stick, float dt)
{
    VerticalControl *v = &vertical;
    float target = manual_pwm(stick);
    dt = clampf_v(dt, 0.0f, 0.012f);
    if (v->phase == V_MANUAL || v->phase == V_ACQUIRE)
    {
        // If the laser cannot see the floor, avoid snapping to zero after
        // sustained flight-level power. This never authorises a thrust rise.
        if (!v->airborne && v->pwm >= 380.0f && !v->good)
        {
            v->powered_s += dt;
            if (v->powered_s >= 0.20f) v->airborne = 1;
        }
        else v->powered_s = 0.0f;
    }
    // A bottom command during the first few range frames must not cut
    // power merely because the airborne observation is not complete yet.
    if (stick < THR_MOTOR_START && (v->elevated || (v->pwm >= 380.0f && !v->good)))
        v->airborne = 1;
    if (stick >= V_ABORT_STICK) v->bottom_latched = 0;
    else if (stick < THR_MOTOR_START && v->airborne && v->pwm > 0.0f)
        v->bottom_latched = 1;
    if (v->bottom_latched &&
        (v->phase == V_MANUAL || v->phase == V_ACQUIRE || v->phase == V_HOLD ||
         (v->phase == V_RETURN && v->rundown_s == 0.0f && v->good >= 3)))
    {
        if (v->good >= 3 && v->hover > 0.0f) begin_landing(v, dt);
        else
        {
            if (v->hover == 0.0f) v->hover = V_ASSUMED_HOVER;
            v->phase = V_RETURN;
            v->rundown_s = 0.0f;
        }
    }
    if (v->phase == V_LAND && stick >= V_ABORT_STICK)
        vertical_release();
    if (v->phase == V_HOLD || v->phase == V_LAND)
    {
        target = v->hover + v->correction;
        if (v->phase == V_LAND)
            landing_pwm(v, target, dt);
        else
            v->pwm = approach(v->pwm, target, 600.0f * dt);
        return 0;
    }
    if (v->phase == V_FLARE || v->phase == V_RETURN)
    {
        // Reject bottom-stick jitter during flare. Once final power-down
        // has begun, stick movement must not cause a ground restart.
        if (stick < THR_MOTOR_START ||
            (v->phase == V_RETURN && v->bottom_latched) ||
            (v->phase == V_FLARE && (stick < V_ABORT_STICK || v->rundown_s >= 0.50f)))
        {
            // Below 40 mm there is no reliable range. Avoid removing most
            // thrust during the last centimetres, then finish the rundown.
            float slope;
            v->rundown_s += dt;
            if (v->phase == V_FLARE)
                slope = v->rundown_s < 1.00f ? 26.0f : 400.0f;
            else if (v->pwm > v->hover + 10.0f)
                slope = 260.0f;
            else
                slope = v->rundown_s < 0.70f ? 35.0f : 90.0f;
            v->pwm = approach(v->pwm, 0.0f, slope * dt);
            return v->pwm <= 0.0f;
        }
        v->phase = V_RETURN;
        v->rundown_s = 0.0f;
        if (fabsf(target - v->pwm) <= 30.0f &&
            (v->good >= 3 || target <= v->hover + 10.0f))
        {
            float applied = v->pwm;
            v->phase = V_MANUAL;
            v->stable = 0;
            v->pwm = approach(applied, manual_limit(v, target, dt), 600.0f * dt);
        }
        else
        {
            // No step up on a lost upper range reading, even at full stick.
            if (target > v->hover)
            {
                target = v->hover;
                if (v->good < 3 && target > v->pwm) target = v->pwm;
            }
            if (target < v->pwm && v->good >= 3)
                target = manual_limit(v, target, dt);
            v->pwm = approach(v->pwm, target, 140.0f * dt);
        }
        return 0;
    }
    if (stick < THR_MOTOR_START)
    {
        v->pwm = 0.0f;
        v->stable = v->elevated = 0;
    }
    else
    {
        float rise = v->pwm < 350.0f ? 580.0f : V_MANUAL_RISE;
        target = manual_limit(v, target, dt);
        if (v->pwm < THR_MOTOR_START) v->pwm = THR_MOTOR_START;
        v->pwm = approach(v->pwm, target, (target > v->pwm ? rise : 360.0f) * dt);
    }
    return 0;
}
