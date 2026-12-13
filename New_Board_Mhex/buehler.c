#include "buehler.h"

#include <math.h>
#include <stddef.h>

#define BUEHLER_EPSILON 0.0001f

//Main logic for the buehler clock was derived from CMU's code for a mini rhex. AI was then used for better organizing the buehler clock code
//into one file that would allow each servo to have its own easily adjustable buehler clock
// Link : https://github.com/robomechanics/MiniRHex

static float wrap_degrees(float angle)
{
    //Keep the result in [-180, 180)
    while (angle >= 180.0f) angle -= 360.0f;
    while (angle < -180.0f) angle += 360.0f;
    return angle;
}

static bool valid_config(const Buehler *b)
{
    if (b == NULL) return false;
    if (b->period_ms == 0U) return false;
    if (!(b->duty > 0.0f && b->duty < 1.0f)) return false;
    if (!(b->sweep_deg > 0.0f && b->sweep_deg < 360.0f)) return false;
    if (b->direction != 1 && b->direction != -1) return false;
    if (!isfinite(b->duty) || !isfinite(b->sweep_deg) ||
        !isfinite(b->down_deg) || !isfinite(b->phase)) return false;

    /* The original trajectory assumes the sweep fits within a revolution. */
    if (!b->pronk && b->sweep_deg >= 360.0f) return false;
    return true;
}

bool buehler_recalculate(Buehler *b)
{
    float stance_ms;
    float swing_ms;

    if (!valid_config(b)) {
        if (b != NULL) b->configured = false;
        return false;
    }

    stance_ms = (float)b->period_ms * b->duty;
    swing_ms = (float)b->period_ms - stance_ms;

    if (stance_ms <= BUEHLER_EPSILON || swing_ms <= BUEHLER_EPSILON) {
        b->configured = false;
        return false;
    }

    if (b->pronk) {
        /*
         * CMU Mini RHex pronk trajectory:
         * down -> down-sweep/2 (recovery), -> down (stance),
         * -> down+sweep/2 (stance), -> down (recovery).
         */
        b->ground_speed = b->sweep_deg / stance_ms;
        b->recovery_speed = -b->sweep_deg / swing_ms;

        b->theta[0] = b->down_deg;
        b->time_ms[0] = 0.0f;

        b->theta[1] = b->down_deg - b->sweep_deg * 0.5f;
        b->time_ms[1] = b->time_ms[0] +
            (b->theta[1] - b->theta[0]) / b->recovery_speed;

        b->theta[2] = b->down_deg;
        b->time_ms[2] = b->time_ms[1] +
            (b->theta[2] - b->theta[1]) / b->ground_speed;

        b->theta[3] = b->down_deg + b->sweep_deg * 0.5f;
        /* The final stance keyframe is at period - swing time. */
        b->time_ms[3] = b->time_ms[2] +
            (b->theta[3] - b->theta[2]) / b->ground_speed;
    } else {
        /*
         * CMU Mini RHex walking trajectory:
         * down-180 -> down-sweep/2 (recovery), -> down (stance),
         * -> down+sweep/2 (stance), -> down+180 (recovery).
         */
        b->ground_speed = b->sweep_deg / stance_ms;
        b->recovery_speed = (360.0f - b->sweep_deg) / swing_ms;

        b->theta[0] = b->down_deg - 180.0f;
        b->time_ms[0] = 0.0f;

        b->theta[1] = b->down_deg - b->sweep_deg * 0.5f;
        b->time_ms[1] = b->time_ms[0] +
            (b->theta[1] - b->theta[0]) / b->recovery_speed;

        b->theta[2] = b->down_deg;
        b->time_ms[2] = b->time_ms[1] +
            (b->theta[2] - b->theta[1]) / b->ground_speed;

        b->theta[3] = b->down_deg + b->sweep_deg * 0.5f;
        b->time_ms[3] = b->time_ms[2] +
            (b->theta[3] - b->theta[2]) / b->ground_speed;
    }

    b->configured = true;
    return true;
}

bool buehler_init(Buehler *b,
                  uint32_t now_ms,
                  uint32_t period_ms,
                  float duty,
                  float sweep_deg,
                  float down_deg,
                  float phase,
                  int8_t direction,
                  bool pronk)
{
    if (b == NULL) return false;

    b->period_ms = period_ms;
    b->duty = duty;
    b->sweep_deg = sweep_deg;
    b->down_deg = down_deg;
    b->phase = phase;
    b->direction = direction;
    b->pronk = pronk;
    b->start_ms = now_ms;
    b->configured = false;

    return buehler_recalculate(b);
}

#define DEFINE_SETTER(name, field, type)                 \
bool name(Buehler *b, type value)                         \
{                                                        \
    type old_value;                                      \
    if (b == NULL) return false;                         \
    old_value = b->field;                                \
    b->field = value;                                    \
    if (!buehler_recalculate(b)) {                       \
        b->field = old_value;                            \
        (void)buehler_recalculate(b);                    \
        return false;                                    \
    }                                                    \
    return true;                                         \
}

DEFINE_SETTER(buehler_set_period, period_ms, uint32_t)
DEFINE_SETTER(buehler_set_duty, duty, float)
DEFINE_SETTER(buehler_set_sweep, sweep_deg, float)
DEFINE_SETTER(buehler_set_down, down_deg, float)
DEFINE_SETTER(buehler_set_phase, phase, float)
DEFINE_SETTER(buehler_set_pronk, pronk, bool)

bool buehler_set_direction(Buehler *b, int8_t direction)
{
    if (b != NULL) {
        b->direction = (direction >= 0) ? 1 : -1;
        return true;
    }
    return false;
}

void buehler_restart(Buehler *b, uint32_t now_ms)
{
    if (b != NULL) b->start_ms = now_ms;
}

bool buehler_update(const Buehler *b, uint32_t now_ms, BuehlerDesired *out)
{
    uint32_t elapsed_ms;
    float phase_ms;
    float cycle_time;
    float t;
    float theta;
    float velocity;

    if (b == NULL || out == NULL || !b->configured || b->period_ms == 0U)
        return false;

    /*
     * Unsigned subtraction is intentional: it remains correct across the
     * uint32_t millisecond counter rollover, provided updates are < 2^32 ms apart.
     */
    elapsed_ms = now_ms - b->start_ms;
    phase_ms = b->phase * (float)b->period_ms;
    cycle_time = (float)b->period_ms;

    t = fmodf((float)elapsed_ms - phase_ms, cycle_time);
    if (t < 0.0f) t += cycle_time;

    if (t < b->time_ms[1]) {
        theta = b->theta[0] + t * b->recovery_speed;
        velocity = b->recovery_speed;
    } else if (t < b->time_ms[2]) {
        theta = b->theta[1] + (t - b->time_ms[1]) * b->ground_speed;
        velocity = b->ground_speed;
    } else if (t < b->time_ms[3]) {
        theta = b->theta[2] + (t - b->time_ms[2]) * b->ground_speed;
        velocity = b->ground_speed;
    } else {
        /*
         * For walking this is the final recovery segment.
         * For pronk it returns from theta[3] to theta[0].
         */
        theta = b->theta[3] + (t - b->time_ms[3]) * b->recovery_speed;
        velocity = b->recovery_speed;
    }

    out->position_deg = wrap_degrees(theta) * (float)b->direction;
    out->velocity_deg_per_ms = velocity * (float)b->direction;
    return true;
}

uint32_t buehler_get_period(const Buehler *b) { return (b != NULL) ? b->period_ms : 0U; }
float buehler_get_duty(const Buehler *b) { return (b != NULL) ? b->duty : 0.0f; }
float buehler_get_sweep(const Buehler *b) { return (b != NULL) ? b->sweep_deg : 0.0f; }
float buehler_get_down(const Buehler *b) { return (b != NULL) ? b->down_deg : 0.0f; }
float buehler_get_phase(const Buehler *b) { return (b != NULL) ? b->phase : 0.0f; }
int8_t buehler_get_direction(const Buehler *b) { return (b != NULL) ? b->direction : 0; }
bool buehler_get_pronk(const Buehler *b) { return (b != NULL) ? b->pronk : false; }
