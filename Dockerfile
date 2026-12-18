# ratasim in a container: for macOS and Windows (or a Linux without the libraries), headless runs and videos.
# The repository is mounted, not copied: its builds (firmware, meshes) stay in it, as on Linux.
#
#   docker build -t ratasim .
#   docker run --rm -it -v "$PWD":/ratasim -u "$(id -u):$(id -g)" ratasim doctor
#   docker run --rm -it -v "$PWD":/ratasim -u "$(id -u):$(id -g)" ratasim ukmarsbot --headless --record ukmarsbot.mp4
#
# No window (no screen in the container): --headless, --record, --json. Its builds are this image's: on a Linux
# host, the host's own runs then use them too (or delete ratasim/*/build to build them again).
# MuJoCo as the times of docs/simulated-times.md were measured with (another version: other runs, at the edge)
FROM ubuntu:24.04
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update -q && apt-get install -y -q --no-install-recommends \
        git python3 python3-venv python3-tk build-essential g++ ffmpeg ca-certificates \
        libgl1 libegl1 libglu1-mesa libxrender1 libxcursor1 libxft2 libxinerama1 \
    && rm -rf /var/lib/apt/lists/*
RUN python3 -m venv /venv && /venv/bin/pip install --no-cache-dir mujoco==4.0.1 numpy pillow gmsh pyte
ENV PATH=/venv/bin:$PATH PYTHONPATH=/ratasim MUJOCO_GL=egl HOME=/tmp
# the repository's owner is not the container's user: git may read it (submodules asked for)
RUN git config --system --add safe.directory '*'
WORKDIR /ratasim
ENTRYPOINT ["python3", "-m", "ratasim"]
CMD ["help"]
