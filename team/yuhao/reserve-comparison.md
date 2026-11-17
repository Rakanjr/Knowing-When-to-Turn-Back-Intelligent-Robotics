# Controlled reserve comparison

Charge before decision: 8.0 units. Route home: 3.0 m.
Distance and elapsed time for each decision are zero. Each row uses a new battery.
Drain: 0.5 units/m and 0.01 units/s.
Return speed: 0.15 m/s. Fixed reserve: 5.0 units.
Uncertainty reserve: 2.0 + 10.0 * position_std.

| Position spread (m) | Mode | Return cost | Reserve | Threshold | Decision |
|---|---|---|---|---|---|
| 0.0 | fixed | 1.700 | 5.000 | 6.700 | explore |
| 0.0 | uncertainty | 1.700 | 2.000 | 3.700 | explore |
| 0.1 | fixed | 1.700 | 5.000 | 6.700 | explore |
| 0.1 | uncertainty | 1.700 | 3.000 | 4.700 | explore |
| 0.3 | fixed | 1.700 | 5.000 | 6.700 | explore |
| 0.3 | uncertainty | 1.700 | 5.000 | 6.700 | explore |
| 0.5 | fixed | 1.700 | 5.000 | 6.700 | explore |
| 0.5 | uncertainty | 1.700 | 7.000 | 8.700 | return |
| 1.0 | fixed | 1.700 | 5.000 | 6.700 | explore |
| 1.0 | uncertainty | 1.700 | 12.000 | 13.700 | return |

These controlled inputs demonstrate decision sensitivity. Navigation success and
exploration coverage require integrated experiments with real planner and SLAM outputs.
