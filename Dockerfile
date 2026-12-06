# Fast-dRRT (IROS 2020, Mangette & Tokekar) -- headless replication in GNU Octave
#
# The upstream code is MATLAB (R2019, uses MATLAB-only polyshape and the
# Automated Driving Toolbox for visualisation). This image runs it in GNU
# Octave with a minimal polyshape shim (docker/octave_shim/) and rebuilds the
# swept-vehicle polygons stored as opaque MATLAB objects in PRM_V6.mat.
#
# Build:
#   docker build --progress=plain -t osrr/cmangette__fast-drrt:demo .
# Run the demo (shim self-test, Fast-dRRT on the bundled 12-vehicle
# intersection for 3 seeds, dRRT* baseline with a time limit):
#   docker run --rm --name osrr_fastdrrt osrr/cmangette__fast-drrt:demo
# Single run with options:
#   docker run --rm -e PLANNER=fast_dRRT -e NROBOTS=12 -e SEED=4 \
#     osrr/cmangette__fast-drrt:demo octave-cli /repo/docker/run_demo.m
FROM ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && \
    apt-get install -y --no-install-recommends octave coreutils && \
    rm -rf /var/lib/apt/lists/*

COPY . /repo
ENV REPO=/repo
WORKDIR /repo
CMD ["bash", "/repo/docker/run_demo.sh"]
