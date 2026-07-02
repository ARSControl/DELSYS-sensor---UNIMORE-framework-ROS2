COMPOSE := docker compose
SERVICE := delsys-demo
ROS_SETUP := /opt/ros/humble/setup.bash

.PHONY: build ros-build up down logs shell clean xhost

build:
	$(COMPOSE) build

ros-build:
	$(COMPOSE) run --rm $(SERVICE) bash -lc 'source $(ROS_SETUP) && cd "$$ROS_WS" && colcon build --symlink-install'

up: xhost
	$(COMPOSE) up

down:
	$(COMPOSE) down

logs:
	$(COMPOSE) logs -f $(SERVICE)

shell: xhost
	$(COMPOSE) run --rm $(SERVICE) bash

clean:
	$(COMPOSE) down --volumes --remove-orphans

xhost:
	xhost +local:docker >/dev/null 2>&1 || true
