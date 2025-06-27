FROM python:3.10.12-slim AS builder
COPY requirements.txt /requirements.txt

RUN pip install -r requirements.txt

FROM ghcr.io/sloretz/ros:humble-desktop-full AS base

# copy over all python files from builder stage
COPY --from=builder /usr/local /usr/local

# any utilities you want
RUN apt-get update && apt-get install -y git wget python3-pip vim net-tools netcat

# configure DISPLAY env variable for novnc connection
ENV DISPLAY=:2

# set root directory
WORKDIR /spot-control

CMD ["/bin/bash"]