# NEO (Haviland & Corke, RA-L 2021): headless replication of the motion-planning
# benchmark (Experiment 2) on the five PR2 scenes shipped in examples/.
#
# The repository only contains the scene definitions (obstacles, PR2 base pose,
# right-arm configurations), which open the Swift browser simulator. The NEO
# controller lives in the Robotics Toolbox for Python; docker/neo_benchmark.py
# runs the upstream scene scripts unchanged (headless Swift stub) and drives
# the PR2 right arm with NEO between every pair of configurations.
#
# Build:  docker build -t osrr/jhavl__neo:demo .
# Run:    docker run --rm --cpus=3 osrr/jhavl__neo:demo
#         (all 198 problems; -e NEO_SCENES=bookshelf,tunnel for a subset,
#          -e NEO_MAX_PROBLEMS=5 for a quick check; see docker/neo_benchmark.py)
# CPU only. On hosts whose default Docker runtime is nvidia, add
#   -e NVIDIA_VISIBLE_DEVICES=void
FROM python:3.10-slim

RUN apt-get update \
    && apt-get install -y --no-install-recommends build-essential \
    && rm -rf /var/lib/apt/lists/*

ENV MAKEFLAGS=-j3 \
    PYTHONDONTWRITEBYTECODE=1 \
    PYTHONWARNINGS=ignore

# rtb-data 2.x no longer ships pr2_description and spatialgeometry >= 1.2
# breaks URDF loading in roboticstoolbox 1.1.1, so both are pinned.
RUN pip install --no-cache-dir \
        "numpy<2" \
        "roboticstoolbox-python==1.1.1" \
        "rtb-data==1.0.1" \
        "spatialgeometry==1.1.0" \
        "spatialmath-python==1.1.19" \
        "swift-sim==1.1.0" \
        "qpsolvers[quadprog]==4.13.0" \
        "pybullet==3.2.7"

RUN useradd -m -u 1000 neo
WORKDIR /home/neo/neo
COPY --chown=neo:neo examples/ examples/
COPY --chown=neo:neo docker/ docker/
USER neo

CMD ["bash", "docker/run_demo.sh"]
