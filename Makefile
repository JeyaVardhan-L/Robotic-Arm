UV := uv run --frozen

.PHONY: setup lint types test generate check-generated

setup:
	uv sync --frozen

lint:
	$(UV) ruff check .
	$(UV) ruff format --check .

types:
	$(UV) mypy

test: lint types
	$(UV) pytest

generate:
	$(UV) python -m robot.generate
	$(UV) python -m robot.hardware_todo

check-generated:
	$(UV) python -m robot.generate --check
