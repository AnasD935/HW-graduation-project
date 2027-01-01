FROM ros:lyrical-ros-base
RUN apt-get update && apt-get install -y --no-install-recommends python3-serial ros-lyrical-rosbridge-server && rm -rf /var/lib/apt/lists/*
WORKDIR /app
COPY *.py schema.sql run.sh ./
RUN python3 -m unittest && bash -n run.sh
CMD ["bash","run.sh"]
