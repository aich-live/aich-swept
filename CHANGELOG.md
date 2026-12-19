# Changelog

## 0.2.0 (unreleased)

- Add seven synthetic vehicle routing benchmarks with directed bay entry, fit and sweep replay checks.
- Reuse terrain planes throughout a search. Defer hull construction until a terrain face
  needs clipping or an obstacle overlaps the swept bounds.
