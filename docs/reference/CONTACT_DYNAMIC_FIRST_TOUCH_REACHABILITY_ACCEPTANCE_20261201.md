# Independent acceptance — fixed-pair dynamic first-touch diagnosis (2026-12-01)

Scope: offline diagnosis of the existing synthetic seed-0 pair; no new plant, solver, controller change or scientific qualification. Joint feasibility of another control sequence remains UNKNOWN. 100 ms dwell requires first contact by 1001.9 s; 1 s observation cannot fit after positive-gap Tc under the frozen 1002 s deadline.

- Stage: `dynamic-first-contact-reachability-20261201`; stage digest `0eeb613ab06d3b98bb858ed836a79ca3c42e5ca5471516974f4c117721db45a3`.
- Job: `dynamic-first-contac-20261201-102135-dc9666c8d81e`; result digest `0dd91dfdd2e1a6207c67308bf5f217efdeb43430910e0f1b0c32a790c04fa5fd`.
- Reviewed snapshot: `36c70286e51ae9fecb92c6d30e5cb02e6ce159aa831789c8dd02641ec5d88aa1`.
- Independent checks: 26/26 manifest files; 191 archived before files, exact 8-path delta; canonical result and logs match; six tests passed; diagnosis, both CSVs, SVG, PDF and PNG reproduced byte-for-byte. Each arm: 18 terminal u0, 20 capture adoptions, 200 samples, positive gap and zero model normal load throughout. No first contact; dwell NOT_OBSERVED.
- CENTER_RELATIVE raw SHA-256 `f892c19bc471d47520208bc0dbc9bc6876c4eabf43fd4cdd9b541ea8df5b41ca`; entry gap 3.971999 mm, deadline gap 1.601166 mm, deadline max tangential speed 0.176937 m/s.
- CONTACT_POINT raw SHA-256 `cbbe18dbc8c99efe2403ebb53b4e6069340c3ee6483c875cdf539af27c3a604b`; entry gap 3.989433 mm, deadline gap 1.647451 mm, deadline max tangential speed 0.179397 m/s.
- See [diagnosis](CONTACT_DYNAMIC_FIRST_TOUCH_REACHABILITY.md), [build guide](../guides/CONTACT_DYNAMIC_FIRST_TOUCH_REACHABILITY_BUILD.md), and [final vector figure](figures/dynamic-first-touch-budget-20261201.pdf), SHA-256 `95c12ff88d116da85f86fb6b1ba155cb9770f0c06710d9d8e6cd0144062aa53e`. The figure uses archived model observations and separate forecasts; it is not simulator footage. Source data and additional figures remain in the sealed execution evidence directory.
