# Changelog

## 0.2.1 (2026-12-20)

- Document the public API and check the printed output of three examples.
- Add a live swept path diagram and a guide to vehicle and site inputs.
- Add repository and homepage metadata and a tag workflow for release archives and npm staging.

## 0.2.0 (2026-12-20)

- Add seven synthetic vehicle routing benchmarks with directed bay entry, fit and sweep replay checks.
- Reuse terrain planes throughout a search. Defer hull construction until a terrain face
  needs clipping or an obstacle overlaps the swept bounds.
