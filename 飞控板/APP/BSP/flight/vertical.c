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

// Do not feed the stick straight through when its meaning changes, especially
// at full climb or full descent. Match the current output before handing back.
void vertical_release(void)
{
    float pwm = vertical.pwm;
    float hover = vertical.hover;
    VerticalPhase old = vertical.phase;
    if (old == V_FLARE || old == V_RETURN)
    {
        fix_height = 0;
        return;
    }
    vertical_reset();
    vertical.pwm = pwm;
    if (old == V_HOLD)
    {
        vertical.hover = hover;
        vertical.phase = V_RETURN;
    }
}

static void acquire(float mm, int16_t stick)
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
    if (++v->stable < 7) return;
    v->entry_stick = (uint16_t)stick;
    v->hover = v->pwm;
    v->prev_mm = v->height_mm = v->target_mm = mm;
    fix_height = (uint16_t)(mm + 0.5f);
    v->phase = V_HOLD;
}

static float stick_rate(const VerticalControl *v, int16_t stick)
{
    // Neutral includes both physical midpoint and the stick at engagement.
    float low = clampf_v((float)v->entry_stick - 20.0f, 330.0f, 450.0f);
    float high = clampf_v((float)v->entry_stick + 20.0f, 550.0f, 570.0f);
    if (stick > high) return V_UP_MM_S * (stick - high) / (1000.0f - high);
    if (stick < low) return -V_DOWN_MM_S * (low - stick) / low;
    return 0.0f;
}

uint8_t vertical_sample(uint16_t distance, float cosine, float accel_g,
                        float dt, int16_t stick)
{
    VerticalControl *v = &vertical;
    float mm, dv, alpha, measured, desired, up, down, error, step, out;
    if (distance < 40 || distance > 2000 || !(cosine >= 0.90f && cosine <= 1.01f))
        return 0;
    mm = distance * cosine;
    if (v->phase == V_ACQUIRE)
    {
        acquire(mm, stick);
        return 1;
    }
    if (v->phase != V_HOLD || !(dt >= 0.010f && dt <= 0.072f)) return 0;
    // A discontinuity may be an obstacle or a bad reading. Do not integrate it.
    if (fabsf(mm - v->prev_mm) > 30.0f + 1800.0f * dt) return 0;
    measured = (mm - v->prev_mm) / dt;
    v->prev_mm = mm;
    // Bounded short-term acceleration prediction. Each laser frame anchors
    // velocity, avoiding open-loop integration of IMU bias during a dropout.
    dv = (accel_g >= 0.5f && accel_g <= 1.5f) ?
         clampf_v((accel_g - 1.0f) * 9810.0f, -2000.0f, 2000.0f) * dt : 0.0f;
    alpha = dt / (0.09f + dt);
    v->speed_mm_s += alpha * (measured - v->speed_mm_s) + (1.0f - alpha) * 0.45f * dv;
    v->height_mm += dt / (0.045f + dt) * (mm - v->height_mm);

    // Only a deliberate bottom command and repeated near-ground observations
    // allow the final rundown. A single bad reading cannot declare touchdown.
    if (stick < THR_MOTOR_START && mm <= V_LAND_MM && v->height_mm <= V_LAND_MM &&
        fabsf(v->speed_mm_s) < 180.0f)
    {
        if (++v->near_count >= 4)
        {
            v->phase = V_FLARE;
            return 1;
        }
    }
    else v->near_count = 0;

    desired = stick_rate(v, stick);
    up = clampf_v((V_CEILING_MM - v->height_mm) * 1.5f, 0.0f, V_UP_MM_S);
    down = clampf_v((v->height_mm - 160.0f) * 0.8f, V_NEAR_MM_S, V_DOWN_MM_S);
    desired = clampf_v(desired, -down, up);
    // Centre brakes immediately. A new climb/descent command is ramped.
    if (desired == 0.0f || desired * v->rate < 0.0f)
    {
        if (v->rate != 0.0f) v->target_mm = v->height_mm;
        v->rate = 0.0f;
    }
    v->rate = approach(v->rate, desired, 1000.0f * dt);
    v->rate = clampf_v(v->rate, -down, up);
    v->target_mm += v->rate * dt;
    v->target_mm = clampf_v(v->target_mm, v->height_mm - 100.0f, v->height_mm + 100.0f);
    v->target_mm = clampf_v(v->target_mm, 40.0f, V_CEILING_MM);
    fix_height = (uint16_t)(v->target_mm + 0.5f);

    // Height P -> rate target; rate PI -> differential collective PWM.
    v->command_mm_s = clampf_v(v->rate + V_HEIGHT_P * (v->target_mm - v->height_mm),
                                -down, up);
    error = v->command_mm_s - v->speed_mm_s;
    step = V_SPEED_I * error * dt;
    out = V_SPEED_P * error + v->integral;
    if (!((out >= V_MAX_CORRECTION && step > 0.0f) ||
          (out <= -V_MAX_CORRECTION && step < 0.0f)))
        v->integral = clampf_v(v->integral + step, -28.0f, 28.0f);
    v->correction = clampf_v(V_SPEED_P * error + v->integral,
                             -V_MAX_CORRECTION, V_MAX_CORRECTION);
    return 1;
}

uint8_t vertical_step(int16_t stick, float dt)
{
    VerticalControl *v = &vertical;
    float target = manual_pwm(stick);
    dt = clampf_v(dt, 0.0f, 0.012f);
    if (v->phase == V_HOLD)
    {
        v->pwm = approach(v->pwm, v->hover + v->correction, 600.0f * dt);
        return 0;
    }
    if (v->phase == V_FLARE || v->phase == V_RETURN)
    {
        // Reject bottom-stick jitter during flare. Once final power-down
        // has begun, stick movement must not cause a ground restart.
        if (stick < THR_MOTOR_START ||
            (v->phase == V_FLARE && (stick < 120 || v->rundown_s >= 0.50f)))
        {
            // Below 40 mm there is no reliable range. Avoid removing most
            // thrust during the last centimetres, then finish the rundown.
            float slope;
            v->rundown_s += dt;
            if (v->phase == V_FLARE)
                slope = v->rundown_s < 0.50f ? 32.0f : 400.0f;
            else
                slope = v->rundown_s < 0.70f ? 35.0f : 90.0f;
            v->pwm = approach(v->pwm, 0.0f, slope * dt);
            return v->pwm <= 0.0f;
        }
        v->phase = V_RETURN;
        v->rundown_s = 0.0f;
        if (fabsf(target - v->pwm) <= 30.0f)
        {
            float applied = v->pwm;
            vertical_reset();
            v->pwm = approach(applied, target, 600.0f * dt);
        }
        else
        {
            // No step up on a lost upper range reading, even at full stick.
            if (target > v->hover)
            {
                target = v->hover;
                if (target > v->pwm) target = v->pwm;
            }
            v->pwm = approach(v->pwm, target, 140.0f * dt);
        }
        return 0;
    }
    if (stick < THR_MOTOR_START) v->pwm = 0.0f;
    else
    {
        if (v->pwm < THR_MOTOR_START) v->pwm = THR_MOTOR_START;
        v->pwm = approach(v->pwm, target, (target > v->pwm ? 650.0f : 900.0f) * dt);
    }
    return 0;
}
