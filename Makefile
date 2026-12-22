UV := uv run --frozen

.PHONY: setup lint types test generate check-generated site

setup:
	uv sync --frozen
	cd site && npm ci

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
	$(UV) python -m robot.render

check-generated:
	$(UV) python -m robot.generate --check

site:
	cd site && npm run check && npm run build
