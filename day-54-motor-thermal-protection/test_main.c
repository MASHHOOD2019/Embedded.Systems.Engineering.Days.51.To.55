/*
 * test_main.c - checks for the I2t motor thermal protection model.
 * Plain assert-style harness: every check is counted, failures print
 * the line, and the exit code is non-zero if anything failed.
 * A short scenario table is printed first for the README screenshot.
 */
#include "motor_thermal.h"

#include <math.h>
#include <stdio.h>

static int checks_run = 0;
static int checks_failed = 0;

#define CHECK(cond)                                                     \
    do {                                                                \
        checks_run++;                                                   \
        if (!(cond)) {                                                  \
            checks_failed++;                                            \
            printf("FAIL line %d: %s\n", __LINE__, #cond);              \
        }                                                               \
    } while (0)

/* Run at a fixed current until trip or max_seconds; return trip time
 * in seconds, or -1 if it never tripped. */
static double run_until_trip(mt_protection_t *p, double current_a,
                             double dt_s, double max_seconds)
{
    double t = 0.0;
    while (t < max_seconds) {
        if (mt_update(p, current_a, true, dt_s) != MT_OK) {
            return -2.0;
        }
        t += dt_s;
        if (mt_is_tripped(p)) {
            return t;
        }
    }
    return -1.0;
}

static mt_protection_t fresh(int trip_class)
{
    mt_config_t cfg = mt_default_config(10.0);   /* 10 A nameplate */
    cfg.trip_class = trip_class;
    mt_protection_t p;
    (void)mt_init(&p, &cfg);
    return p;
}

int main(void)
{
    printf("Motor thermal protection (10 A rated, class 10 unless noted)\n");

    /* Scenario table, then the same numbers asserted below. */
    {
        mt_protection_t p = fresh(10);
        double t = run_until_trip(&p, 15.0, 0.5, 3600.0);
        printf("  1.5x rated (15 A) sustained : thermal trip at %.0f s\n", t);
    }
    {
        mt_protection_t p = fresh(10);
        double t = run_until_trip(&p, 72.0, 0.1, 60.0);
        printf("  7.2x rated (72 A) locked rotor: thermal trip at %.1f s\n", t);
    }
    {
        mt_protection_t p = fresh(10);
        (void)mt_update(&p, 130.0, true, 0.1);
        printf("  13x rated (130 A) fault     : instant trip, state %d\n",
               (int)mt_state(&p));
    }

    /* Rated and 1.05x current must never trip (IEC no-trip point). */
    {
        mt_protection_t p = fresh(10);
        double t = run_until_trip(&p, 10.0, 1.0, 7200.0);
        CHECK(t == -1.0);
        CHECK(mt_thermal_state(&p) > 0.70 && mt_thermal_state(&p) < 0.80);
    }
    {
        mt_protection_t p = fresh(10);
        double t = run_until_trip(&p, 10.5, 1.0, 7200.0);
        CHECK(t == -1.0);
        CHECK(mt_thermal_state(&p) < 0.90);
    }

    /* Sustained overloads trip in the expected bands. */
    {
        mt_protection_t p = fresh(10);
        double t = run_until_trip(&p, 12.0, 1.0, 7200.0);   /* 1.2x */
        CHECK(t > 60.0 && t < 7200.0);
        CHECK(mt_state(&p) == MT_STATE_TRIPPED_THERMAL);
    }
    {
        mt_protection_t p = fresh(10);
        double t = run_until_trip(&p, 15.0, 0.5, 3600.0);   /* 1.5x */
        CHECK(t > 180.0 && t < 300.0);
    }
    {
        mt_protection_t p = fresh(10);
        double t = run_until_trip(&p, 72.0, 0.1, 60.0);     /* 7.2x */
        CHECK(t >= 4.0 && t <= 10.0);                       /* class 10 */
    }
    {
        mt_protection_t p = fresh(20);
        double t = run_until_trip(&p, 72.0, 0.1, 60.0);
        CHECK(t >= 6.0 && t <= 20.0);                       /* class 20 */
    }
    {
        mt_protection_t p = fresh(30);
        double t = run_until_trip(&p, 72.0, 0.1, 60.0);
        CHECK(t >= 9.0 && t <= 30.0);                       /* class 30 */
    }

    /* Instantaneous path, and just below it stays thermal. */
    {
        mt_protection_t p = fresh(10);
        CHECK(mt_update(&p, 120.0, true, 0.1) == MT_OK);
        CHECK(mt_is_tripped(&p));
        CHECK(mt_state(&p) == MT_STATE_TRIPPED_INSTANT);
    }
    {
        mt_protection_t p = fresh(10);
        CHECK(mt_update(&p, 110.0, true, 0.1) == MT_OK);
        CHECK(!mt_is_tripped(&p));
    }

    /* Lockout: no restart while hot, restart after cooling, and the
     * thermal memory is retained across the reset. */
    {
        mt_protection_t p = fresh(10);
        (void)run_until_trip(&p, 15.0, 0.5, 3600.0);
        CHECK(mt_is_tripped(&p));
        CHECK(!mt_can_restart(&p));
        CHECK(!mt_reset(&p));
        for (int i = 0; i < 600; i++) {          /* 10 min stopped */
            (void)mt_update(&p, 0.0, false, 1.0);
        }
        CHECK(mt_can_restart(&p));
        CHECK(mt_reset(&p));
        CHECK(!mt_is_tripped(&p));
        CHECK(mt_thermal_state(&p) > 0.40);      /* memory kept */
        CHECK(mt_thermal_state(&p) <= 0.5);
    }

    /* Sensor faults fail safe. */
    {
        mt_protection_t p = fresh(10);
        (void)mt_update(&p, NAN, true, 0.1);
        CHECK(mt_state(&p) == MT_STATE_TRIPPED_SENSOR);
    }
    {
        mt_protection_t p = fresh(10);
        (void)mt_update(&p, -3.0, true, 0.1);
        CHECK(mt_state(&p) == MT_STATE_TRIPPED_SENSOR);
    }
    {
        mt_protection_t p = fresh(10);
        (void)mt_update(&p, 500.0, true, 0.1);   /* above 20x ceiling */
        CHECK(mt_state(&p) == MT_STATE_TRIPPED_SENSOR);
    }
    {
        mt_protection_t p = fresh(10);           /* stuck at zero */
        for (int i = 0; i < 25; i++) {
            (void)mt_update(&p, 0.0, true, 0.1);
        }
        CHECK(mt_state(&p) == MT_STATE_TRIPPED_SENSOR);
    }
    {
        mt_protection_t p = fresh(10);           /* brief zero is fine */
        for (int i = 0; i < 10; i++) {
            (void)mt_update(&p, 0.0, true, 0.1);
        }
        (void)mt_update(&p, 10.0, true, 0.1);
        CHECK(!mt_is_tripped(&p));
    }
    {
        mt_protection_t p = fresh(10);           /* stopped: zero normal */
        for (int i = 0; i < 100; i++) {
            (void)mt_update(&p, 0.0, false, 1.0);
        }
        CHECK(!mt_is_tripped(&p));
        CHECK(mt_state(&p) == MT_STATE_READY);
    }

    /* Invalid configuration is rejected at init. */
    {
        mt_protection_t p;
        mt_config_t cfg = mt_default_config(0.0);
        CHECK(mt_init(&p, &cfg) == MT_ERR_CONFIG);
        cfg = mt_default_config(-10.0);
        CHECK(mt_init(&p, &cfg) == MT_ERR_CONFIG);
        cfg = mt_default_config(NAN);
        CHECK(mt_init(&p, &cfg) == MT_ERR_CONFIG);
        cfg = mt_default_config(10.0);
        cfg.trip_class = 15;
        CHECK(mt_init(&p, &cfg) == MT_ERR_CONFIG);
        cfg = mt_default_config(10.0);
        cfg.reset_threshold = 1.0;
        CHECK(mt_init(&p, &cfg) == MT_ERR_CONFIG);
        cfg = mt_default_config(10.0);
        cfg.instant_trip_multiple = 1.5;
        CHECK(mt_init(&p, &cfg) == MT_ERR_CONFIG);
        cfg = mt_default_config(10.0);
        cfg.cooling_factor = 0.5;
        CHECK(mt_init(&p, &cfg) == MT_ERR_CONFIG);
        CHECK(mt_init(NULL, &cfg) == MT_ERR_NULL);
        CHECK(mt_init(&p, NULL) == MT_ERR_NULL);
    }

    /* Invalid dt is rejected and leaves the state untouched. */
    {
        mt_protection_t p = fresh(10);
        (void)mt_update(&p, 15.0, true, 1.0);
        double before = mt_thermal_state(&p);
        CHECK(mt_update(&p, 15.0, true, 0.0) == MT_ERR_INVALID_DT);
        CHECK(mt_update(&p, 15.0, true, -1.0) == MT_ERR_INVALID_DT);
        CHECK(mt_update(&p, 15.0, true, 60.0) == MT_ERR_INVALID_DT);
        CHECK(mt_update(&p, 15.0, true, NAN) == MT_ERR_INVALID_DT);
        CHECK(mt_thermal_state(&p) == before);
        CHECK(mt_update(NULL, 15.0, true, 1.0) == MT_ERR_NULL);
    }

    /* Light-load running cools toward its own equilibrium. */
    {
        mt_protection_t p = fresh(10);
        for (int i = 0; i < 120; i++) {
            (void)mt_update(&p, 15.0, true, 1.0);
        }
        double hot = mt_thermal_state(&p);
        for (int i = 0; i < 300; i++) {
            (void)mt_update(&p, 5.0, true, 1.0);
        }
        CHECK(mt_thermal_state(&p) < hot);
        CHECK(!mt_is_tripped(&p));
    }

    /* Exact exponential step: subdividing dt changes nothing. */
    {
        mt_protection_t a = fresh(10);
        mt_protection_t b = fresh(10);
        for (int i = 0; i < 100; i++) {
            (void)mt_update(&a, 15.0, true, 1.0);
        }
        for (int i = 0; i < 200; i++) {
            (void)mt_update(&b, 15.0, true, 0.5);
        }
        CHECK(fabs(mt_thermal_state(&a) - mt_thermal_state(&b)) < 1e-9);
    }

    printf("%d/%d checks passed\n", checks_run - checks_failed, checks_run);
    return (checks_failed == 0) ? 0 : 1;
}
