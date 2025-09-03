IMAGE:=ghcr.io/ucmercedrobotics/spot-control
NAME:=spot-control
WORKSPACE:=spot-control
NOVNC:=ghcr.io/ucmercedrobotics/docker-novnc

PLATFORM_x86_64  := linux/amd64
PLATFORM_arm64   := linux/arm64
PLATFORM_aarch64 := linux/arm64

PLATFORM := $(or $(PLATFORM_$(shell uname -m)), linux/amd64)
PLATFORM_ARG := --platform $(PLATFORM)

# GPU detection - check if nvidia-docker or nvidia-container-runtime is available
GPU_AVAILABLE := $(shell command -v nvidia-docker >/dev/null 2>&1 && echo "true" || (docker info 2>/dev/null | grep -q nvidia && echo "true" || echo "false"))

# GPU flags - only set if GPU is available
ifeq ($(GPU_AVAILABLE),true)
	GPU_FLAGS := --gpus=all
else
	GPU_FLAGS :=
endif

usage:
	@echo 'Perhaps you meant to run `make sim`, `make build-image`, or `make bash`?'

repo-init:
	python3 -m pip install pre-commit && \
	pre-commit install && \
	git submodule update --init --recursive

shell:
	CONTAINER_PS=$(shell docker ps -aq --filter ancestor=$(IMAGE)) && \
	docker exec -it $${CONTAINER_PS} bash

build-image:
	docker build . -t $(IMAGE) --target base

vnc:
	docker run -d --rm --net=host \
	--platform=$(PLATFORM) \
	--name=novnc \
	$(NOVNC)

bash:
	docker run -it --rm \
	--net=host \
	--privileged \
	$(GPU_FLAGS) \
	-v .:/$(WORKSPACE):Z \
	-v ~/.ssh:/root/.ssh:ro \
	$(IMAGE) bash

run:
	docker run -d --rm \
	--name $(NAME) \
	--net=host \
	--privileged \
	$(GPU_FLAGS) \
	-v ~/.ssh:/root/.ssh:ro \
	$(IMAGE) tail -f /dev/null

stop:
	-docker stop $(NAME) novnc 2>/dev/null

sim: build-image stop run vnc
	tmux new-session -d -s ros
	tmux set-option -t ros remain-on-exit failed

	tmux new-window -d -t ros:1 -n mission-interface 'docker exec -it $(NAME) bash -c "make mission-interface"'
	tmux new-window -d -t ros:2 -n gazebo 'docker exec -it $(NAME) bash -c "make gazebo"'
	tmux new-window -d -t ros:3 -n nav2 'docker exec -it $(NAME) bash -c "make nav2"'
	tmux new-window -d -t ros:4 -n localization 'docker exec -it $(NAME) bash -c "make localization"'
	tmux attach -t ros
	make stop

clean:
	rm -rf build/ install/ log/

in-docker:
	@if [ ! -f /.dockerenv ]; then \
		echo "ERROR: '$(MAKECMDGOALS)' must be run inside Docker" >&2; \
		exit 1; \
	fi

robot-config: in-docker
	rm -rf /root/clearpath/* && \
	cp /spot-control/robot.yaml /root/clearpath/robot.yaml && \
	ros2 run clearpath_generator_common generate_bash -s /root/clearpath && \
	cd /root/clearpath_ws && \
	colcon build --symlink-install

mission-interface: in-docker
	ros2 run mission_interface mission_interface

gazebo: in-docker
	ros2 launch clearpath_gz simulation.launch.py world:=orchard

nav2: in-docker
	ros2 launch husky_sim_nav nav2_bringup.launch.py

localization: in-docker
	ros2 launch husky_sim_nav localization.launch.py

rviz:
	rviz2 --ros-args --remap /tf:=/a200_0000/tf --remap /tf_static:=/a200_0000/tf_static

foxglove: in-docker
	ros2 launch foxglove_bridge foxglove_bridge_launch.xml

all: in-docker
	ros2 launch husky_sim_nav full_launch.launch.py

.PHONY: repo-init shell build-image vnc bash clean mission-interface gazebo nav2 localization rviz foxglove all tmux run in-docker
