/*
 * motor_thermal.h - I2t motor thermal overload protection.
 *
 * A deterministic, allocation-free thermal model of the kind used in
 * electronic overload relays for factory and safety-related motor
 * starters. The model tracks a normalised thermal state theta in
 * [0, 1]: 0 is cold (ambient), 1 is the insulation limit where the
 * protection trips. Heating follows the square of per-unit current;
 * cooling is exponential toward ambient with a longer time constant,
 * matching a stopped or lightly loaded motor.
 *
 * Trip classes follow IEC 60947-4-1: the class number is roughly the
 * maximum seconds to trip at 7.2x setting current from cold
 * (class 10: 4-10 s, class 20: 6-20 s, class 30: 9-30 s).
 *
 * No dynamic allocation, no globals: all state lives in the caller's
 * mt_protection_t, so the module is reentrant per instance and fits
 * small embedded targets. The caller owns the fixed-step tick.
 */
#ifndef MOTOR_THERMAL_H
#define MOTOR_THERMAL_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    MT_OK = 0,
    MT_ERR_NULL,
    MT_ERR_CONFIG,
    MT_ERR_INVALID_DT
} mt_error_t;

typedef enum {
    MT_STATE_READY = 0,          /* cold enough, may run            */
    MT_STATE_RUNNING,            /* running, below trip             */
    MT_STATE_TRIPPED_THERMAL,    /* theta reached 1.0               */
    MT_STATE_TRIPPED_INSTANT,    /* current above instant multiple  */
    MT_STATE_TRIPPED_SENSOR      /* sensor fault, fail-safe trip    */
} mt_state_t;

typedef struct {
    double rated_current_a;        /* nameplate full-load amps, > 0   */
    int    trip_class;             /* 10, 20 or 30 (IEC 60947-4-1)    */
    double time_constant_s;        /* heating tau; 0 = derive by class */
    double cooling_factor;         /* cooling tau = heating tau * this */
    double instant_trip_multiple;  /* e.g. 12.0 x rated, > 2          */
    double reset_threshold;        /* restart allowed at theta <= this */
    double sensor_max_a;           /* plausible sensor ceiling; 0 = 20x */
    double stuck_zero_time_s;      /* zero current while running -> fault */
    double max_dt_s;               /* largest accepted step, > 0      */
} mt_config_t;

typedef struct {
    mt_config_t cfg;
    double theta;                  /* thermal state, 0..1            */
    double stuck_zero_elapsed_s;   /* time at ~zero while running    */
    mt_state_t state;
    bool tripped;                  /* latched until mt_reset succeeds */
} mt_protection_t;

/* Sensible defaults for a class-10 motor; override fields as needed. */
mt_config_t mt_default_config(double rated_current_a);

/* Validate cfg and initialise state (cold, ready). */
mt_error_t mt_init(mt_protection_t *p, const mt_config_t *cfg);

/*
 * Advance the model by one fixed step.
 *   current_a : measured RMS current this step
 *   running   : contactor closed / motor commanded to run
 *   dt_s      : step length, must be in (0, cfg.max_dt_s]
 * Returns MT_ERR_INVALID_DT (state unchanged) for a bad step, so a
 * broken scheduler can never silently stretch or skip protection time.
 * Sensor faults (NaN, negative, above sensor ceiling, or stuck at zero
 * while running) force a fail-safe latched trip: a protection relay
 * that cannot see the current must assume the worst.
 */
mt_error_t mt_update(mt_protection_t *p, double current_a, bool running,
                     double dt_s);

double     mt_thermal_state(const mt_protection_t *p);  /* theta, 0..1 */
mt_state_t mt_state(const mt_protection_t *p);
bool       mt_is_tripped(const mt_protection_t *p);

/* True when a reset would succeed right now (tripped and cooled). */
bool mt_can_restart(const mt_protection_t *p);

/*
 * Clear a latched trip. Succeeds only when theta has cooled to the
 * reset threshold; returns false (trip stays latched) while hot.
 * Thermal memory is kept: theta is not zeroed by a reset.
 */
bool mt_reset(mt_protection_t *p);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_THERMAL_H */
