# Embedded Systems Engineering - Days 51 to 55

Safety-critical embedded C for factory and plant hardware: fail-safe inputs, watchdogs, diagnostics, no dynamic allocation.

## Day 52: Dual-Channel Safety Input Evaluator (C)

[`day-52-dual-channel-safety-input/`](day-52-dual-channel-safety-input/) -
an emergency stop or guard switch wired on two channels is only as
honest as its diagnostics. One welded contact or one short to 24 V must
not silently turn a dual-channel input into a single point of failure.

Research basis: discrepancy analysis is the standard diagnostic in
fail-safe input devices recommended by IEC 61508-6 and ISO 26262: two
redundant channels are compared continuously, disagreement beyond a
configured discrepancy time means a fault (broken wire, short, stuck-at),
and the output goes to the safe state. Safety controllers add sequence
monitoring so a channel stuck in one state is caught at the next cycle.
Sources: https://www.neperis.com/solutions/architecture-1oo1-1oo2-1oo2d/
and https://www.mdpi.com/1424-8220/22/12/4649

Design: header-only C11, no allocation, caller-supplied monotonic tick
with uint32 wraparound handled by signed-difference arithmetic.
Per-channel debounce so contact bounce never reaches the logic,
discrepancy-time monitoring on debounced levels with a latched fault,
sequence monitoring (both channels must be seen demanding a trip
together after power-up or a fault before any permissive), and a
fail-safe default: bad config, unknown state or fault all remove the
permissive. A fault clears only through a full re-sequence, never just
because the channels agree again.

Tests: 30 checks pass, compiled clean with
`gcc -std=c11 -Wall -Wextra -Werror -pedantic`.

```bash
cd day-52-dual-channel-safety-input
gcc -std=c11 -Wall -Wextra -Werror -pedantic test_safety_input.c -o test_safety_input
./test_safety_input
```

![Day 52 actual test output](docs/screenshots/day-52-output.svg)

## Contributors

- **Mashhood Ali** ([@MASHHOOD2019](https://github.com/MASHHOOD2019)) - author and maintainer.

## License

MIT. See [LICENSE](LICENSE).
