IMAGE:=ghcr.io/ucmercedrobotics/spot-control
WORKSPACE:=spot-control
NOVNC:=ghcr.io/ucmercedrobotics/docker-novnc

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

mission-interface:
	ros2 run mission_interface mission_interface