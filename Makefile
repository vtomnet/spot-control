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

husky: 
	ros2 launch clearpath_gz simulation.launch.py

nav2:
	ros2 launch clearpath_nav2_demos nav2.launch.py use_sim_time:=true setup_path:=/root/clearpath/

localization:
	ros2 launch clearpath_nav2_demos localization.launch.py use_sim_time:=true setup_path:=/root/clearpath/

rviz:
	ros2 launch clearpath_viz view_navigation.launch.py namespace:=a200_0000 setup_path:=/root/clearpath/

follower:
	ros2 run husky_sim_nav husky_nav_controller

.PHONY: repo-init shell build-image vnc bash clean mission-interface husky