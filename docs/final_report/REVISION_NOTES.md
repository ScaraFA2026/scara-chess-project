# Rubric revision notes

Revised December 9, 2026.

## Changes made

| Requested fix | Revision |
| --- | --- |
| System and power diagram | Added external 24 V distribution, 5 V/3.3 V conversion, common ground and the Jetson’s separate adapter. Explained the power paths in the introduction. |
| Equations and simulation | Clarified radial-error notation. Added a seeded 640,000-case study, executable script, plot and JSON results. The board placement and probability models are explicit assumptions. Maximum sampled error 2.403 mm, deterministic allocation 2.909 mm. |
| Schematics | Included all five complete original PCB sheets and a separate Nucleo connection diagram. Module internals remain identified as a missing vendor schematic. Schematic pages use A3 landscape to preserve legibility. |
| Verification | Removed the obsolete illustration table. Added quantitative completion procedures, sample counts and acceptance criteria alongside the results actually available. Unfinished tests are identified. |
| Encoder omission | Explained drive-feedback and home-switch operation, reply deadlines and homing deadlines. Retained the gap against independent angular accuracy instead of substituting a resolution specification. |
| Final BOM | Replaced the outdated component mix with the final configuration inventory, quantities, vendors, unit prices and extended costs. Unconfirmed prices remain TODO. Priced subtotal $1,139.11, plus remaining parts. |
| Uncertainty and future work | Quantified the 3% missed inputs, two-axis positioning ambiguity and commanded step increment. Added encoder/load-detection, PCB power integration and Jetson GPU benchmarking alternatives. |
| Editorial | Refreshed contents, caption numbering and first-citation reference order. Corrected acronym definitions and cropped the graph footer in Word. Added manufacturer documentation, complete URLs and access dates. |
| Page limit | Main text remains within the supplied 20-page body limit. Complete schematics and additional references increase total physical pages. The checked PDF has 12 main-text pages and 26 physical pages total. |

## Remaining information needed

These are completion items for real project records. The report carries corresponding TODO markers.

1. Dial-gauge x/y readings by target, reference uncertainty, payload and approach directions.
2. Live vision TP/FN counts, averaging convention, exact checkpoint and definition of one trial.
3. Independent loaded joint-angle/backlash measurements.
4. Camera-mount drift after cycling.
5. Loaded Z-height error, carried/standing piece heights and clearance-path coverage.
6. Deliberate pickup-offset and compliance-stroke measurements.
7. Power load currents, load-sweep points and observation duration.
8. Magnet current, switching waveform, temperature and dedicated cycle test.
9. CAN message count, game duration and application-loss tally.
10. Ten-startup success/failure tally.
11. Longest completed-update interval, numerical command error and settling trace.
12. Button latency, separate rotary counts and hardware fault-injection tally.
13. Vendor circuit for the installed MOSFET module and exact motor, buck and supply models.
14. Missing final prices in the BOM. Known project budget amounts are retained as estimates.

No new physical experiment is claimed by the added simulation or completion procedures. The Mac GPU timing comparison motivates a Jetson experiment and does not establish Jetson GPU latency.
