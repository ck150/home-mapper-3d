# Third-Party Vendored Dependencies

This project follows a **minimal vendoring policy** for offline, mirror-proof builds (no internet, no `apt-get`, partial package mirrors):

- Default to **zero external dependencies** in `engines/cpp`, `engines/rust`, and `tests/conformance`.
- Only vendor small, permissively licensed dependencies here (e.g., single-header C++ libraries or minimal Rust crates) when the engineering trade-off clearly justifies avoiding hand-rolled code.
- Every vendored artifact must include its original license file and version provenance.
