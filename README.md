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

## Day 54: Motor Thermal Overload Protection (C/Embedded)

[`day-54-motor-thermal-protection/`](day-54-motor-thermal-protection/) - An I2t thermal overload protection model for factory and safety-related motor starters, written in allocation-free C11. It follows the winding thermal state instead of a plain current threshold, so a motor can start and run at rated load but trips before sustained overload, locked rotor or a failed current sensor can damage it.

Research basis: IEC 60947-4-1 defines trip classes 10A, 10, 20 and 30 by the cold-state trip time at 7.2 times setting current, roughly locked-rotor current: class 10 trips in 4 to 10 seconds, class 20 in 6 to 20 and class 30 in 9 to 30. At the low end the relay must not trip at 1.05 times setting and must trip within two hours at 1.2 times, with 1.5 times bounded at minutes scale by class. The I2t inverse-time curve is deliberately shaped to mirror the motor heating curve and stay below the damage curve, tolerating normal 6 to 8 times starting inrush for a few seconds. Electronic relays keep thermal memory across restarts, so accumulated heat is not forgotten when power cycles. Sources: https://relayprotect.com/motor-overload-protection/ and https://stoklink.com/blogs/technical/thermal-overload-relay-engineering-guide

Design: The model tracks a normalised thermal state theta from 0 (cold) to 1 (trip), with equilibrium theta set by the square of per-unit current divided by a 1.15 pickup factor, so rated current settles near 0.76 and 1.05 times never trips while 1.2 times and above do. Each fixed step uses the exact exponential update, making the result stable for any valid dt and independent of step subdivision, and heating time constants are derived from the selected trip class (270/540/810 seconds) unless explicitly configured. Cooling runs three times slower than heating by default, a trip latches until theta falls to the reset threshold, and reset keeps thermal memory instead of zeroing it. A separate instantaneous path trips immediately above a configurable multiple (default 12 times rated, above locked-rotor current), while sensor faults such as NaN, negative, over-range or stuck-at-zero while running force a fail-safe latched trip. Invalid configuration and invalid dt are rejected with explicit error codes and leave the state untouched, and there is no dynamic allocation or global state.

Tests: 48/48 checks pass, covering rated and 1.05 times current never tripping over two simulated hours, 1.2 and 1.5 times overload trip bands, 7.2 times trips inside the class 10, 20 and 30 windows, instantaneous trip and just-below-threshold behaviour, restart lockout while hot, cooling then successful reset with thermal memory retained, all sensor fault modes, invalid configuration rejection, invalid dt leaving state unchanged, light-load cooling, and dt-subdivision determinism.

```bash
cd day-54-motor-thermal-protection
gcc -std=c11 -Wall -Wextra -Werror -pedantic -O2 -o test_motor_thermal motor_thermal.c test_main.c -lm
./test_motor_thermal
```

![Day 54 actual test output](docs/screenshots/day-54-output.svg)

## Contributors

- **Mashhood Ali** ([@MASHHOOD2019](https://github.com/MASHHOOD2019)) - author and maintainer.

## License

MIT. See [LICENSE](LICENSE).
