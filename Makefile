UV := uv run --frozen

.PHONY: setup lint types test

setup:
	uv sync --frozen

lint:
	$(UV) ruff check .
	$(UV) ruff format --check .

types:
	$(UV) mypy

test: lint types
	$(UV) pytest
