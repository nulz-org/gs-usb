SHELL := /bin/sh
.DEFAULT_GOAL := help

UV ?= uv

.PHONY: help lint typecheck check test build hooks-install

help:
	@printf '%s\n' \
		'Usage: make <target>' \
		'' \
		'Targets:' \
		'  help           Show this help.' \
		'  lint           Run ruff, deptry, vulture, file_limits, actionlint, shellcheck, and tombi.' \
		'  typecheck      Run strict ty type checks.' \
		'  check          Run all static analysis checks (lint + typecheck).' \
		'  test           Run pytest suite.' \
		'  build          Build wheel and sdist and run isolated import smoke checks.' \
		'  hooks-install  Install local pre-commit hooks.'

lint:
	$(UV) run ruff check .
	$(UV) run ruff format --check .
	$(UV) run deptry .
	$(UV) run vulture
	$(UV) run python scripts/check_file_limits.py
	$(UV) run actionlint -shellcheck shellcheck
	@if git rev-parse --is-inside-work-tree >/dev/null 2>&1; then \
		git ls-files --cached --others --exclude-standard -- '*.sh' | while IFS= read -r f; do \
			if [ -f "$$f" ]; then \
				$(UV) run shellcheck "$$f" || exit 1; \
			fi; \
		done; \
	fi
	$(UV) run tombi lint --offline --error-on-warnings

typecheck:
	$(UV) run ty check

check: lint typecheck

test:
	$(UV) run pytest

build:
	rm -rf dist
	$(UV) build
	@UV="$(UV)" bash -euo pipefail -c ' \
		shopt -s nullglob; \
		wheels=(dist/*.whl); \
		sdists=(dist/*.tar.gz); \
		test "$${#wheels[@]}" -eq 1; \
		test "$${#sdists[@]}" -eq 1; \
		expected_version="$$("$$UV" run --no-project --python 3.11 python -c '\''import pathlib, tomllib; print(tomllib.loads(pathlib.Path("pyproject.toml").read_text("utf-8"))["project"]["version"])'\'')"; \
		smoke_code='\''import os, nulz_gsusb as ng; expected = os.environ["EXPECTED_VERSION"]; assert ng.__version__ == expected, f"{ng.__version__} != {expected}"; assert hasattr(ng, "NativeGsUsbBus"); assert hasattr(ng, "CandleLightIsoTpTransport")'\''; \
		EXPECTED_VERSION="$${expected_version}" "$$UV" run --isolated --no-project --python 3.11 --with "$${wheels[0]}" python -c "$${smoke_code}"; \
		EXPECTED_VERSION="$${expected_version}" "$$UV" run --isolated --no-project --python 3.11 --with "$${sdists[0]}" python -c "$${smoke_code}"; \
	'

hooks-install:
	$(UV) run pre-commit install
