# Final revision notes

Updated December 9, 2026. The checked report has **10 main-text pages and exactly 20 physical pages**, including front matter, references and appendices, meeting the owner’s stricter total-page limit.

- Kept the reported V3 camera-replay results of 96.31% recall and 95.2% F1. Captures came from real board runs on the Jetson and were scored against hand-labeled ground truth. The displayed graph covers 100 images; the team reports 1,000 trials overall. Raw counts, averaging convention and checkpoint identifier are unavailable.
- Credited the dial gauge at the electromagnet as the physical positioning test. The reported return deviation was within 3 mm in about 100 trials. The probe-direction result does not separately establish two-axis radial error or the 0.10 mm numerical allocation.
- Removed the separate conditional positioning simulation and its graph at the owner’s request. Kept the analytical design budget, clearly distinguished from measurements.
- Replaced unavailable-measurement TODOs with final statements of what was tested and what remains unverified. Appendix A procedures describe acceptance methods, not additional completed experiments.
- Completed the cost estimate at **$1,752.30** for hardware and development and **$22,002.30** with estimated labor. The **$230 Jetson** was bought at Micro Center in summer 2026 before the project. The 24 V supply was borrowed. The $50 materials allowance is included once.
- Recorded verified vendor estimates and their sources in [bom_prices.json](source/bom_prices.json). Motors use an explicit **$15 each allowance**, since a current Amazon quote was not accessible. Earlier engineering records identify a NEMA 17 lift, while the owner requested NEMA 14 pricing. The allowance does not identify the installed model. The buck line uses a published Amazon six-pack record of $10.99, with two modules required.
- Condensed repeated explanations, combined verification into one matrix, and placed two complete schematic sheets on each portrait A3 appendix page. Retained 12-point body text, one-inch margins, chapter page breaks, all test graphics and the full BOM.
- Preserved the full PCB schematic appendix, external 24 V distribution, Nucleo wiring, weekly responsibilities and shared Ian/Nithin firmware credit. Updated figure numbering, references and cached contents.

No new physical measurements were generated. Remaining limits include independent angular/backlash and camera-drift tests, loaded Z error, pickup-offset/compliance tests, power load-current/duration records, magnet electrical characterization, CAN frame counts, startup and fault-injection tallies, completed-update timing, and separate input latency/false counts. The owner has no further records available for these items.
