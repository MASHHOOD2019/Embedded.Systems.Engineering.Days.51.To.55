#include <assert.h>
#include <stdio.h>
#include "safety_input.h"

static int checks;
#define CHECK(cond) do { checks++; assert(cond); } while (0)

/* Feed a steady level pair from t0 for dur ms in 1 ms steps. */
static si_output_t feed(si_t *si, bool a, bool b, uint32_t t0, uint32_t dur)
{
    si_output_t out = {0};
    for (uint32_t i = 0; i <= dur; i++) {
        out = si_update(si, a, b, t0 + i);
    }
    return out;
}

int main(void)
{
    const si_config_t cfg = { .debounce_ms = 10, .discrepancy_ms = 100 };
    si_t si;
    si_output_t out;

    /* 1. Power-up with channels inactive: no permissive until the
     *    sequence (both active, then both released) is proven. */
    CHECK(si_init(&si, &cfg, 0));
    out = feed(&si, false, false, 0, 50);
    CHECK(!out.permissive && out.trip);
    CHECK(out.state == SI_STATE_WAIT_SEQUENCE);

    /* 2. Press (both active), release (both inactive): permissive. */
    out = feed(&si, true, true, 51, 50);
    CHECK(!out.permissive);
    out = feed(&si, false, false, 102, 50);
    CHECK(out.permissive && !out.trip);
    CHECK(out.state == SI_STATE_RUN);

    /* 3. Contact bounce shorter than debounce never trips. */
    for (uint32_t t = 200; t < 260; t++) {
        out = si_update(&si, (t % 4) < 2, false, t);
    }
    CHECK(out.permissive);

    /* 4. Genuine press on both channels trips after debounce. */
    out = feed(&si, true, true, 300, 9);
    CHECK(out.permissive); /* still inside debounce window */
    out = feed(&si, true, true, 310, 5);
    CHECK(!out.permissive && out.trip && out.fault == SI_OK);
    out = feed(&si, false, false, 400, 50);
    CHECK(out.permissive);

    /* 5. Brief channel skew inside the discrepancy window: no fault. */
    out = feed(&si, true, false, 500, 50); /* A first */
    CHECK(out.fault == SI_OK);
    out = feed(&si, true, true, 551, 50);  /* B catches up */
    CHECK(out.fault == SI_OK && !out.permissive);
    out = feed(&si, false, false, 700, 50);
    CHECK(out.permissive);

    /* 6. Welded contact: A stuck inactive while B demands a trip.
     *    Discrepancy beyond the window latches a fault, permissive off. */
    out = feed(&si, false, true, 800, 200);
    CHECK(out.fault == SI_FAULT_DISCREPANCY);
    CHECK(out.state == SI_STATE_FAULT);
    CHECK(!out.permissive && out.trip);

    /* 7. Fault does not clear just because channels agree inactive:
     *    the stuck channel could still be welded. */
    out = feed(&si, false, false, 1100, 100);
    CHECK(out.state == SI_STATE_FAULT && !out.permissive);

    /* 8. Full re-sequence clears it: both active, then both released. */
    out = feed(&si, true, true, 1300, 50);
    CHECK(out.state == SI_STATE_WAIT_SEQUENCE && out.fault == SI_OK);
    out = feed(&si, false, false, 1400, 50);
    CHECK(out.permissive && out.state == SI_STATE_RUN);

    /* 9. Short to supply on one channel (stuck active) also faults. */
    out = feed(&si, true, false, 2000, 200);
    CHECK(out.fault == SI_FAULT_DISCREPANCY && !out.permissive);

    /* 10. Invalid configs latch a config fault and never permit. */
    const si_config_t bad1 = { .debounce_ms = 0, .discrepancy_ms = 100 };
    const si_config_t bad2 = { .debounce_ms = 100, .discrepancy_ms = 100 };
    const si_config_t bad3 = { .debounce_ms = 10, .discrepancy_ms = 99999 };
    CHECK(!si_init(&si, &bad1, 0));
    CHECK(!si_init(&si, &bad2, 0));
    CHECK(!si_init(&si, &bad3, 0));
    out = feed(&si, true, true, 0, 50);
    out = feed(&si, false, false, 100, 50);
    CHECK(!out.permissive && out.fault == SI_FAULT_CONFIG);

    /* 11. Tick wraparound: sequence across the uint32 boundary works. */
    uint32_t t0 = 0xFFFFFFF0u;
    CHECK(si_init(&si, &cfg, t0));
    out = feed(&si, true, true, t0, 40);       /* wraps mid-feed */
    out = feed(&si, false, false, t0 + 41, 40);
    CHECK(out.permissive);

    /* 12. Discrepancy exactly at the window edge is not yet a fault;
     *     one millisecond beyond it is. */
    CHECK(si_init(&si, &cfg, 0));
    out = feed(&si, true, true, 0, 50);
    out = feed(&si, false, false, 100, 50);
    CHECK(out.permissive);
    /* A goes active at t=200 raw, debounced at 210; discrepancy clock
     * starts at 210, window 100 -> fault only after t=310. */
    out = feed(&si, true, false, 200, 110); /* through t=310 */
    CHECK(out.fault == SI_OK);
    out = si_update(&si, true, false, 311);
    CHECK(out.fault == SI_FAULT_DISCREPANCY);

    printf("dual-channel safety input: %d checks passed\n", checks);
    return 0;
}
