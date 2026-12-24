UV := uv run --frozen

.PHONY: setup lint types test generate check-generated labs vectors site ros-build ros-test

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

# Every experiment, with fixed seeds.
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
	$(UV) --group coppelia python -m labs.lab05_simulators  # over an hour; see the file
	$(UV) python -m labs.lab06_sensitivity
	$(UV) python -m labs.lab07_identification

# Reference answers the browser kinematics is tested against.
vectors:
	PYTHONPATH=. $(UV) python site/test/make_vectors.py

site:
	cd site && npm test && npm run check && npm run build

ROS_SETUP ?= /opt/ros/lyrical/setup.bash

# Build the ROS 2 workspace against the system Python (not the uv environment).
ros-build:
	bash -c 'source $(ROS_SETUP) && cd ros2_ws && colcon build --symlink-install'

# Headless launch tests against Gazebo, with the output kept in ros2_ws/log.
ros-test: ros-build
	bash -c 'set -o pipefail; source $(ROS_SETUP) && source ros2_ws/install/setup.bash && \
	  mkdir -p ros2_ws/log && \
	  for t in motion demo; do launch_test ros2_ws/src/arm_app/test/test_$$t.py || exit 1; done \
	  2>&1 | tee ros2_ws/log/ros-test.log'
