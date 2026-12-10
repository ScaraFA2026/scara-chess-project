# Report source

`build_report.py` generates the editable report from the images in `assets` and the prices in `bom_prices.json`. It records unavailable measurements as verification limits. The conditional positioning simulation was removed from the delivered report at the owner’s request.

## Rebuild

Python authoring requires python-docx. Diagram generation requires ReportLab. Converting diagrams and original schematic sheets to PNG requires Poppler.

1. Run `draw_diagrams.py` only when changing the final custom-PCB system, interface or wiring diagrams. Convert its PDFs to PNG with `pdftoppm` at 180 dpi.
2. The five schematic PNGs reproduce `reference/PCB_schematics.pdf` at 190 dpi.
3. Run `build_report.py`. It writes `ECE445_Final_Report.docx` in this source directory’s parent.
4. Refresh the contents in Word or LibreOffice and export to PDF. Check every page, including the landscape sheets.

`toc_pages.json` holds verified cached page numbers for the delivered DOCX. Update it if pagination changes. Citations are numbered automatically in first-use order. Update prices and their basis in the JSON register, which drives both report cost tables. Preserve the distinction between quoted prices, reported costs and purchasing allowances.

The corrected loop graph preserves every original pixel outside two label rectangles. Its [edit record](assets/loop-frequency-corrected-provenance.json) records the built-in image-tool prompt, masks and zero changed data pixels. The original supplied PNG remains in `reference/loop-frequency-original.png`. The owner confirmed that its simulated labels were a typo.
