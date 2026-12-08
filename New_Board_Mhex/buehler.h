#ifndef BUEHLER_H
#define BUEHLER_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * One Buehler clock per motor.
 *
 * Units:
 *   period_ms : milliseconds
 *   phase     : fraction of one cycle, normally [0.0, 1.0)
 *   sweep_deg : degrees
 *   down_deg  : degrees
 *   output position: degrees
 *   output velocity: degrees / millisecond
 *
 */
typedef struct
{
    float position_deg;
    float velocity_deg_per_ms;
} BuehlerDesired;

typedef struct
{
    /* User configuration */
    uint32_t period_ms;
    float duty;
    float sweep_deg;
    float down_deg;
    float phase;
    int8_t direction;       /* +1 or -1 */
    bool pronk;

    /* Clock origin */
    uint32_t start_ms;

    /* Derived trajectory data (normally do not edit directly) */
    float recovery_speed;
    float ground_speed;
    float theta[4];
    float time_ms[4];
    bool configured;
} Buehler;

/* Initialize one instance. Returns false if the configuration is invalid. */
bool buehler_init(Buehler *b,
                  uint32_t now_ms,
                  uint32_t period_ms,
                  float duty,
                  float sweep_deg,
                  float down_deg,
                  float phase,
                  int8_t direction,
                  bool pronk);

/* Recalculate the trajectory after changing configuration. */
bool buehler_recalculate(Buehler *b);

/* Individual setters. Each validates and recalculates the trajectory. */
bool buehler_set_period(Buehler *b, uint32_t period_ms);
bool buehler_set_duty(Buehler *b, float duty);
bool buehler_set_sweep(Buehler *b, float sweep_deg);
bool buehler_set_down(Buehler *b, float down_deg);
bool buehler_set_phase(Buehler *b, float phase);
bool buehler_set_direction(Buehler *b, int8_t direction);
bool buehler_set_pronk(Buehler *b, bool pronk);

/* Change the clock origin without changing the gait configuration. */
void buehler_restart(Buehler *b, uint32_t now_ms);

/* Calculate desired position and velocity at the supplied millisecond tick. */
bool buehler_update(const Buehler *b, uint32_t now_ms, BuehlerDesired *out);

/* Configuration getters. */
uint32_t buehler_get_period(const Buehler *b);
float buehler_get_duty(const Buehler *b);
float buehler_get_sweep(const Buehler *b);
float buehler_get_down(const Buehler *b);
float buehler_get_phase(const Buehler *b);
int8_t buehler_get_direction(const Buehler *b);
bool buehler_get_pronk(const Buehler *b);

#ifdef __cplusplus
}
#endif

#endif /* BUEHLER_H */
