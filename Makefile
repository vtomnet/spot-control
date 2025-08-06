IMAGE:=ghcr.io/ucmercedrobotics/spot-control
WORKSPACE:=spot-control
NOVNC:=ghcr.io/ucmercedrobotics/docker-novnc

# Automatic Docker platform detection based on host architecture
UNAME_M := $(shell uname -m)
ifeq ($(UNAME_M),x86_64)
    PLATFORM := linux/amd64
else ifeq ($(UNAME_M),arm64)
    PLATFORM := linux/arm64
else ifeq ($(UNAME_M),aarch64)
    PLATFORM := linux/arm64
else
    PLATFORM := linux/amd64
endif

PLATFORM_ARG := --platform $(PLATFORM)

# GPU detection - check if nvidia-docker or nvidia-container-runtime is available
GPU_AVAILABLE := $(shell command -v nvidia-docker >/dev/null 2>&1 && echo "true" || (docker info 2>/dev/null | grep -q nvidia && echo "true" || echo "false"))

# GPU flags - only set if GPU is available
ifeq ($(GPU_AVAILABLE),true)
    GPU_FLAGS := --gpus=all
else
    GPU_FLAGS :=
endif

repo-init:
	python3 -m pip install pre-commit && \
	pre-commit install && \
	git submodule update --init --recursive

shell:
	CONTAINER_PS=$(shell docker ps -aq --filter ancestor=${IMAGE}) && \
	docker exec -it $${CONTAINER_PS} bash

build-image:
	docker build . -t ${IMAGE} --target base

vnc:
	docker run -d --rm --net=host \
	--platform=${PLATFORM} \
	--name=novnc \
	${NOVNC}

bash:
	docker run -it --rm \
	--net=host \
	--privileged \
	$(GPU_FLAGS) \
	-v .:/${WORKSPACE}:Z \
	-v ~/.ssh:/root/.ssh:ro \
	${IMAGE} bash

clean:
	rm -rf build/ install/ log/

robot-config:
	rm -rf /root/clearpath/* && \
	cp /spot-control/robot.yaml /root/clearpath/robot.yaml && \
	ros2 run clearpath_generator_common generate_bash -s /root/clearpath && \
	cd /root/clearpath_ws && \
	colcon build --symlink-install

mission-interface:
	ros2 run mission_interface mission_interface

gazebo:
	ros2 launch clearpath_gz simulation.launch.py world:=orchard

nav2:
	ros2 launch husky_sim_nav nav2_bringup.launch.py

localization:
	ros2 launch husky_sim_nav localization.launch.py

rviz:
	rviz2 --ros-args --remap /tf:=/a200_0000/tf --remap /tf_static:=/a200_0000/tf_static

foxglove:
	ros2 launch foxglove_bridge foxglove_bridge_launch.xml

all:
	ros2 launch husky_sim_nav full_launch.launch.py

.PHONY: repo-init shell build-image vnc bash clean mission-interface gazebo nav2 localization rviz foxglove all
