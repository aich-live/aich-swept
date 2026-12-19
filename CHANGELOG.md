# Changelog

## 0.2.0 (unreleased)

- Add seven synthetic vehicle routing benchmarks with directed bay entry, fit and sweep replay checks.
- Reuse terrain planes throughout a search and skip height calculations on zero-height meshes
  while checking wheel support at every crossing interval. Defer obstacle hull construction
  until a candidate overlaps the swept bounds.
