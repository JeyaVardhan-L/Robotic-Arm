UV := uv run --frozen

.PHONY: setup lint types test generate check-generated labs site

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

# Every experiment, with fixed seeds. Rendering clips needs EGL and ffmpeg.
labs: export OPENBLAS_NUM_THREADS = 1
labs: export OMP_NUM_THREADS = 1
labs:
	$(UV) python -m labs.model_agreement
	$(UV) python -m labs.workspace
	$(UV) python -m labs.ik_benchmark
	$(UV) python -m labs.torque_budget
	$(UV) python -m labs.lab01_step_and_tracking
	$(UV) python -m labs.lab02_payload_and_spring
	$(UV) python -m labs.lab03_controllers
	$(UV) python -m labs.lab04_pick_and_place

site:
	cd site && npm run check && npm run build
