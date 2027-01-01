/*
 * motor_thermal.c - see motor_thermal.h for the model description.
 *
 * Model equations (per step, exact exponential form so any valid dt
 * is stable and the result is independent of step subdivision):
 *   per-unit current   u       = I / I_rated
 *   equilibrium state  theta_eq = (u / 1.15)^2
 *   theta += (theta_eq - theta) * (1 - exp(-dt / tau))
 * The 1.15 pickup factor means rated current settles at theta ~0.76
 * and 1.05x at ~0.83 (no trip, as IEC 60947-4-1 requires), while
 * 1.2x settles above 1 and trips in minutes and 7.2x trips in the
 * class window. Heating tau by class (10/20/30 -> 270/540/810 s)
 * puts the cold 7.2x trip at roughly 7/14/21 s, inside the standard
 * windows. Cooling uses tau * cooling_factor (default 3x): a stopped
 * motor sheds heat far slower than a running fan-cooled one gains it.
 */
#include "motor_thermal.h"

#include <math.h>
#include <stddef.h>

#define MT_PICKUP_FACTOR   1.15
#define MT_ZERO_FRACTION   0.02   /* below 2% of rated counts as zero */

static double class_time_constant_s(int trip_class)
{
    switch (trip_class) {
    case 10: return 270.0;
    case 20: return 540.0;
    case 30: return 810.0;
    default: return 0.0;
    }
}

mt_config_t mt_default_config(double rated_current_a)
{
    mt_config_t cfg;
    cfg.rated_current_a = rated_current_a;
    cfg.trip_class = 10;
    cfg.time_constant_s = 0.0;        /* derive from trip class */
    cfg.cooling_factor = 3.0;
    cfg.instant_trip_multiple = 12.0;
    cfg.reset_threshold = 0.5;
    cfg.sensor_max_a = 0.0;           /* derive: 20x rated */
    cfg.stuck_zero_time_s = 2.0;
    cfg.max_dt_s = 5.0;
    return cfg;
}

static bool config_valid(const mt_config_t *cfg)
{
    if (!isfinite(cfg->rated_current_a) || cfg->rated_current_a <= 0.0) {
        return false;
    }
    if (class_time_constant_s(cfg->trip_class) <= 0.0) {
        return false;
    }
    if (!isfinite(cfg->time_constant_s) || cfg->time_constant_s < 0.0) {
        return false;
    }
    if (!isfinite(cfg->cooling_factor) || cfg->cooling_factor < 1.0) {
        return false;
    }
    /* Instant trip must sit above locked-rotor current (~7.2x) so a
     * normal start is judged by the thermal model, not the fast path,
     * but a short-circuit-level current still cuts immediately. */
    if (!isfinite(cfg->instant_trip_multiple) ||
        cfg->instant_trip_multiple <= 2.0) {
        return false;
    }
    if (!isfinite(cfg->reset_threshold) ||
        cfg->reset_threshold <= 0.0 || cfg->reset_threshold >= 1.0) {
        return false;
    }
    if (!isfinite(cfg->sensor_max_a) || cfg->sensor_max_a < 0.0 ||
        (cfg->sensor_max_a > 0.0 &&
         cfg->sensor_max_a <= cfg->rated_current_a)) {
        return false;
    }
    if (!isfinite(cfg->stuck_zero_time_s) || cfg->stuck_zero_time_s <= 0.0) {
        return false;
    }
    if (!isfinite(cfg->max_dt_s) || cfg->max_dt_s <= 0.0) {
        return false;
    }
    return true;
}

mt_error_t mt_init(mt_protection_t *p, const mt_config_t *cfg)
{
    if (p == NULL || cfg == NULL) {
        return MT_ERR_NULL;
    }
    if (!config_valid(cfg)) {
        return MT_ERR_CONFIG;
    }
    p->cfg = *cfg;
    if (p->cfg.time_constant_s == 0.0) {
        p->cfg.time_constant_s = class_time_constant_s(cfg->trip_class);
    }
    if (p->cfg.sensor_max_a == 0.0) {
        p->cfg.sensor_max_a = 20.0 * cfg->rated_current_a;
    }
    p->theta = 0.0;
    p->stuck_zero_elapsed_s = 0.0;
    p->state = MT_STATE_READY;
    p->tripped = false;
    return MT_OK;
}

static void latch_trip(mt_protection_t *p, mt_state_t trip_state)
{
    p->state = trip_state;
    p->tripped = true;
}

mt_error_t mt_update(mt_protection_t *p, double current_a, bool running,
                     double dt_s)
{
    if (p == NULL) {
        return MT_ERR_NULL;
    }
    if (!isfinite(dt_s) || dt_s <= 0.0 || dt_s > p->cfg.max_dt_s) {
        return MT_ERR_INVALID_DT;
    }

    /* Sensor plausibility first: fail safe on anything impossible. */
    if (!isfinite(current_a) || current_a < 0.0 ||
        current_a > p->cfg.sensor_max_a) {
        latch_trip(p, MT_STATE_TRIPPED_SENSOR);
        return MT_OK;
    }

    if (running && current_a < MT_ZERO_FRACTION * p->cfg.rated_current_a) {
        p->stuck_zero_elapsed_s += dt_s;
        if (p->stuck_zero_elapsed_s >= p->cfg.stuck_zero_time_s) {
            latch_trip(p, MT_STATE_TRIPPED_SENSOR);
            return MT_OK;
        }
    } else {
        p->stuck_zero_elapsed_s = 0.0;
    }

    /* Instantaneous path for short-circuit-level current. */
    if (current_a >= p->cfg.instant_trip_multiple * p->cfg.rated_current_a) {
        p->theta = 1.0;
        latch_trip(p, MT_STATE_TRIPPED_INSTANT);
        return MT_OK;
    }

    /* Thermal model. A stopped motor sees no current heating; the
     * measured current is still used when running so light-load
     * running cools toward its own (low) equilibrium. */
    double per_unit = running ? current_a / p->cfg.rated_current_a : 0.0;
    double scaled = per_unit / MT_PICKUP_FACTOR;
    double theta_eq = scaled * scaled;
    double tau = (theta_eq > p->theta)
                     ? p->cfg.time_constant_s
                     : p->cfg.time_constant_s * p->cfg.cooling_factor;
    p->theta += (theta_eq - p->theta) * (1.0 - exp(-dt_s / tau));
    if (p->theta < 0.0) {
        p->theta = 0.0;
    }
    if (p->theta >= 1.0) {
        p->theta = 1.0;
        latch_trip(p, MT_STATE_TRIPPED_THERMAL);
        return MT_OK;
    }

    if (!p->tripped) {
        p->state = running ? MT_STATE_RUNNING : MT_STATE_READY;
    }
    return MT_OK;
}

double mt_thermal_state(const mt_protection_t *p)
{
    return (p == NULL) ? 0.0 : p->theta;
}

mt_state_t mt_state(const mt_protection_t *p)
{
    return (p == NULL) ? MT_STATE_TRIPPED_SENSOR : p->state;
}

bool mt_is_tripped(const mt_protection_t *p)
{
    return (p == NULL) ? true : p->tripped;
}

bool mt_can_restart(const mt_protection_t *p)
{
    if (p == NULL) {
        return false;
    }
    return !p->tripped || p->theta <= p->cfg.reset_threshold;
}

bool mt_reset(mt_protection_t *p)
{
    if (p == NULL || !mt_can_restart(p)) {
        return false;
    }
    p->tripped = false;
    p->stuck_zero_elapsed_s = 0.0;
    p->state = MT_STATE_READY;
    return true;
}
