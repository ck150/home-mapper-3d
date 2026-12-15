.PHONY: help build build-cpp build-rust test test-unit test-cpp test-rust test-conformance test-diff clean

CPP_BUILD_DIR := build/cpp
RUST_DIR := engines/rust

help:
	@echo "Home Mapper 3D — Build & Verification Targets"
	@echo "  make build            Build available engines (C++20 and Rust if cargo present)"
	@echo "  make build-cpp        Build C++20 engine via CMake"
	@echo "  make build-rust       Build Rust engine via Cargo (--offline)"
	@echo "  make test             Run all unit, conformance, and differential tests"
	@echo "  make test-conformance Run Python 3.12 stdlib bundle contract tests"
	@echo "  make test-diff        Run C++20 vs Rust differential tests & timing"
	@echo "  make clean            Remove local build artifacts"

build-cpp:
	cmake -S engines/cpp -B $(CPP_BUILD_DIR) -DCMAKE_BUILD_TYPE=Release
	cmake --build $(CPP_BUILD_DIR) --parallel

build-rust:
	@if command -v cargo >/dev/null 2>&1; then \
		cargo build --manifest-path $(RUST_DIR)/Cargo.toml --release --offline; \
	else \
		echo "[skip] cargo not found on this machine; skipping Rust build."; \
	fi

build: build-cpp build-rust

test-cpp: build-cpp
	ctest --test-dir $(CPP_BUILD_DIR) --output-on-failure

test-rust:
	@if command -v cargo >/dev/null 2>&1; then \
		cargo test --manifest-path $(RUST_DIR)/Cargo.toml --offline; \
	else \
		echo "[skip] cargo not found on this machine; skipping Rust unit tests."; \
	fi

test-unit: test-cpp test-rust

test-conformance: build
	python3 -m unittest discover -s tests/conformance -p "test_bundle_contract.py" -v
	python3 -m unittest discover -s tests/conformance -p "test_m2_autonomous.py" -v

test-diff: build
	python3 -m unittest discover -s tests/conformance -p "test_differential.py" -v

test: test-unit test-conformance test-diff

clean:
	rm -rf build $(RUST_DIR)/target
