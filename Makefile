.PHONY: detect deps build test audit simulation clean

detect:
	./scripts/detect_environment.sh

deps:
	rosdep install --from-paths src --ignore-src -r -y

build:
	colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo

test:
	colcon test --event-handlers console_direct+
	colcon test-result --verbose

audit:
	python3 scripts/validate_repository.py
	python3 -m unittest discover -s test -v

simulation:
	ros2 launch enterprise_arm_bringup full_system.launch.py hardware_mode:=simulation

clean:
	@echo "Remove build/, install/, and log/ manually after confirming no artifacts are needed."
