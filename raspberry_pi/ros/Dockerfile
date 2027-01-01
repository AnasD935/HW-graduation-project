FROM ros:lyrical-ros-base
RUN apt-get update && apt-get install -y --no-install-recommends python3-serial ros-lyrical-rosbridge-server && rm -rf /var/lib/apt/lists/*
WORKDIR /app
COPY bridge.py test_bridge.py run.sh ./
RUN python3 -m unittest && bash -n run.sh
CMD ["bash","run.sh"]
