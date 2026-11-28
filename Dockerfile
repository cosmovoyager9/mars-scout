# Core simulation and benchmark only (no ROS, no Gazebo). GDAL is for the terrain scripts.
FROM python:3.12-slim

RUN apt-get update \
    && apt-get install -y --no-install-recommends gdal-bin curl \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /app
COPY pyproject.toml .
COPY src src
RUN pip install --no-cache-dir -e ".[dev]"
COPY configs configs
COPY scripts scripts
COPY tests tests

# The container runs as the calling user (--user), who can write only to /tmp and the mounted folders.
ENV HOME=/tmp NUMBA_CACHE_DIR=/tmp/numba MPLCONFIGDIR=/tmp/matplotlib PYTEST_ADDOPTS="-p no:cacheprovider"

CMD ["pytest"]
