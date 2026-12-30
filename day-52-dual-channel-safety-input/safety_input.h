/*
 * Dual-channel safety input evaluation (header-only, C11, no allocation).
 *
 * An emergency stop or guard switch wired on two channels is only as
 * honest as its diagnostics. One welded contact, one short to 24 V, or
 * one broken wire must not silently turn a dual-channel input into a
 * single point of failure. This evaluator implements the standard
 * fail-safe input checks used in machinery safety:
 *
 *   - per-channel debounce (contact bounce never reaches the logic),
 *   - discrepancy-time monitoring: the two debounced channels may
 *     disagree only briefly (contact skew); longer means a fault,
 *   - sequence monitoring: after power-up or a fault, both channels
 *     must be seen demanding a trip together before a permissive can
 *     be granted again, proving neither channel is stuck inactive,
 *   - fail-safe default: any fault, bad config, or unknown state
 *     removes the permissive and demands a trip.
 *
 * Channel convention: true = channel demands a trip (button pressed,
 * guard open, or wire broken on a normally-closed loop).
 * The caller supplies a monotonic millisecond tick; uint32 wraparound
 * is handled with signed-difference arithmetic.
 */
#ifndef SAFETY_INPUT_H
#define SAFETY_INPUT_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    SI_OK = 0,
    SI_FAULT_CONFIG,
    SI_FAULT_DISCREPANCY
} si_fault_t;

typedef enum {
    SI_STATE_WAIT_SEQUENCE = 0, /* no permissive until both channels seen active */
    SI_STATE_RUN,               /* sequence proven; permissive follows channels */
    SI_STATE_FAULT              /* latched until a full re-sequence */
} si_state_t;

typedef struct {
    uint32_t debounce_ms;     /* raw level must be stable this long */
    uint32_t discrepancy_ms;  /* max allowed channel disagreement */
} si_config_t;

typedef struct {
    bool permissive;   /* true only when safe to run */
    bool trip;         /* true when a trip is demanded or faulted */
    si_state_t state;
    si_fault_t fault;
} si_output_t;

typedef struct {
    si_config_t cfg;
    si_state_t state;
    si_fault_t fault;
    bool raw_a, raw_b;          /* last raw levels seen */
    bool deb_a, deb_b;          /* debounced levels (init: trip demanded) */
    uint32_t raw_since_a;       /* tick when raw_a last changed */
    uint32_t raw_since_b;
    bool discrepant;            /* channels currently disagree */
    uint32_t discrepant_since;
    bool seen_both_active;      /* sequence proof for current arming */
} si_t;

static inline int32_t si_elapsed(uint32_t now, uint32_t since)
{
    return (int32_t)(now - since); /* correct across uint32 wrap */
}

static inline bool si_config_valid(const si_config_t *cfg)
{
    return cfg != 0 && cfg->debounce_ms > 0 && cfg->debounce_ms <= 1000 &&
           cfg->discrepancy_ms > cfg->debounce_ms &&
           cfg->discrepancy_ms <= 10000;
}

/* Returns false (and latches a config fault) on an invalid config. */
static inline bool si_init(si_t *si, const si_config_t *cfg, uint32_t now_ms)
{
    if (si == 0) {
        return false;
    }
    si->state = SI_STATE_WAIT_SEQUENCE;
    si->fault = SI_OK;
    si->raw_a = si->raw_b = true;
    si->deb_a = si->deb_b = true; /* fail-safe until proven otherwise */
    si->raw_since_a = si->raw_since_b = now_ms;
    si->discrepant = false;
    si->discrepant_since = now_ms;
    si->seen_both_active = false;
    if (!si_config_valid(cfg)) {
        si->cfg.debounce_ms = 0;
        si->cfg.discrepancy_ms = 0;
        si->state = SI_STATE_FAULT;
        si->fault = SI_FAULT_CONFIG;
        return false;
    }
    si->cfg = *cfg;
    return true;
}

static inline bool si_debounce(bool raw, bool *last_raw, uint32_t *since,
                               bool debounced, uint32_t now_ms,
                               uint32_t debounce_ms)
{
    if (raw != *last_raw) {
        *last_raw = raw;
        *since = now_ms;
    }
    if (raw != debounced && si_elapsed(now_ms, *since) >= (int32_t)debounce_ms) {
        return raw;
    }
    return debounced;
}

static inline si_output_t si_update(si_t *si, bool chan_a, bool chan_b,
                                    uint32_t now_ms)
{
    si_output_t out;
    out.permissive = false;
    out.trip = true;
    out.state = si->state;
    out.fault = si->fault;

    if (si->fault == SI_FAULT_CONFIG) {
        return out; /* never recover from a bad config at runtime */
    }

    si->deb_a = si_debounce(chan_a, &si->raw_a, &si->raw_since_a, si->deb_a,
                            now_ms, si->cfg.debounce_ms);
    si->deb_b = si_debounce(chan_b, &si->raw_b, &si->raw_since_b, si->deb_b,
                            now_ms, si->cfg.debounce_ms);

    /* Discrepancy monitoring on debounced levels. */
    if (si->deb_a != si->deb_b) {
        if (!si->discrepant) {
            si->discrepant = true;
            si->discrepant_since = now_ms;
        } else if (si_elapsed(now_ms, si->discrepant_since) >
                   (int32_t)si->cfg.discrepancy_ms) {
            si->state = SI_STATE_FAULT;
            si->fault = SI_FAULT_DISCREPANCY;
            si->seen_both_active = false;
        }
    } else {
        si->discrepant = false;
    }

    /* Sequence proof: both channels demanding a trip together. A fault
     * clears only through this proof, then a clean release. */
    if (si->deb_a && si->deb_b && si->raw_a && si->raw_b) {
        si->seen_both_active = true;
        if (si->state == SI_STATE_FAULT) {
            si->state = SI_STATE_WAIT_SEQUENCE;
            si->fault = SI_OK;
        }
    }

    if (si->state == SI_STATE_WAIT_SEQUENCE && si->seen_both_active &&
        !si->deb_a && !si->deb_b) {
        si->state = SI_STATE_RUN;
    }

    out.state = si->state;
    out.fault = si->fault;
    out.permissive = si->state == SI_STATE_RUN && !si->deb_a && !si->deb_b &&
                     si->fault == SI_OK;
    out.trip = !out.permissive;
    return out;
}

#endif /* SAFETY_INPUT_H */
