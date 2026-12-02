
# syntax=docker/dockerfile:1

# ============================================================
# TITLE: arctos — Container build
# DESCRIPTION: Standardized ROS 2 project container architecture
# AUTHOR: Cole H. Shaigec
# DATE: November 2026
# MAINTAINERS: Boston University Robotics Club
#
# STAGES:
#   development - Interactive ROS 2 development environment
#   builder     - Reproducible ROS workspace build
#   runtime     - Lean deployable application image
#
# DEPENDENCY MANAGEMENT:
#   package.xml    -> ROS dependencies (rosdep)
#   pyproject.toml -> Python dependencies (uv)
#   uv.lock        -> Locked Python dependency versions
#   CMakeLists.txt -> ROS C++ build configuration
#
# The Makefile and Docker Compose configuration provide
# the developer-facing interface.
# ============================================================

# ------------------------------------------------------------
# Stage 1: Development
# ------------------------------------------------------------

FROM ghcr.io/burc-operations-support/launchpad:main AS development
LABEL org.opencontainers.image.title="ARCTOS"

SHELL ["/bin/bash", "-c"]

WORKDIR /workspace

# Identify the Launchpad development environment to shared
# infrastructure tooling, including the Makefile and preflight.
#
# This allows tooling to distinguish container-side execution
# from host-side execution without relying on Docker-specific
# filesystem heuristics.
ENV LAUNCHPAD_ENV=development

# Browser-based RViz display: Xvfb renders in the container and noVNC
# publishes the framebuffer only through Compose's localhost-bound port.
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        novnc \
        websockify \
        x11vnc \
        xvfb \
    && rm -rf /var/lib/apt/lists/*

# Store project Python dependencies outside the bind-mounted
# source tree. The environment can be persisted by Compose.
#
# Use the system Python interpreter supplied by ROS.
# Do not download an independent Python interpreter.
ENV UV_PROJECT_ENVIRONMENT="/opt/venv" \
    UV_PYTHON_DOWNLOADS="never"

# Create the project environment using ROS-compatible Python.
#
# --system-site-packages permits access to system-installed
# Python dependencies, including colcon and setuptools.
#
# ROS-specific Python packages are made available through
# ROS underlay activation in launchpad-env.sh.
#
# Project dependencies remain managed by uv.
RUN uv venv \
    --python /usr/bin/python3 \
    --system-site-packages \
    "${UV_PROJECT_ENVIRONMENT}"

# Install standardized environment activation and container
# startup infrastructure.
#
# Environment initialization is centralized to ensure
# consistent behaviour across interactive terminals,
# automated tests, CI pipelines, and production containers.
COPY --chmod=755 \
    ./scripts/launchpad-env.sh \
    /usr/local/bin/launchpad-env.sh

COPY --chmod=755 \
    ./scripts/liftoff.sh \
    /usr/local/bin/liftoff

# Activate the standardized environment in interactive Bash
# sessions, including VS Code integrated terminals.
#
# Docker exec processes do not inherit environment changes
# made by the container entrypoint.
RUN printf '%s\n' \
    'source /usr/local/bin/launchpad-env.sh' \
    >> /etc/bash.bashrc

# Establish the standardized container startup contract.
ENTRYPOINT ["/usr/local/bin/liftoff"]

# Project source is bind-mounted by Docker Compose.
# Developers do not rebuild this image after source edits.
#
# The Makefile will invoke uv sync, colcon, and test tools.
CMD ["bash"]


# ------------------------------------------------------------
# Stage 2: Builder
# ------------------------------------------------------------

FROM development AS builder

# Copy dependency metadata separately from application code.
# This allows Docker to cache dependency installation when
# source files change but dependency declarations do not.
COPY ./pyproject.toml ./uv.lock /workspace/

# Install locked production Python dependencies.
#
# --no-dev excludes development-only dependency groups.
# --no-install-project avoids installing the root project
# as a separate Python distribution; ROS packages are built
# by colcon instead.
RUN uv sync \
    --locked \
    --no-dev \
    --no-install-project

# Copy ROS package source and manifests.
COPY ./src/ /workspace/src/



# Install ROS build and execution dependencies.
#
# rosdep reads package.xml files throughout src/.
# --ignore-src avoids installing packages built locally.
#
# Each dependency type is supplied with its own flag.
RUN apt-get update \
    && rosdep update --rosdistro "${ROS_DISTRO}" \
    && rosdep install \
        --from-paths /workspace/src \
        --ignore-src \
        --rosdistro "${ROS_DISTRO}" \
        --dependency-types build \
        --dependency-types buildtool \
        --dependency-types build_export \
        --dependency-types buildtool_export \
        --dependency-types exec \
        -y



# Activate the ROS underlay and project Python environment
# before building the workspace.
#
# Explicitly execute colcon using the project interpreter
# to ensure installed Python executables can access
# dependencies managed by uv.
#
# Production builds exclude automated test targets.
RUN source /usr/local/bin/launchpad-env.sh --underlay-only \
    && /opt/venv/bin/python "$(command -v colcon)" build \
        --merge-install \
        --event-handlers console_direct+ \
        --cmake-args \
            -DPython3_EXECUTABLE=/opt/venv/bin/python \
            -DBUILD_TESTING=OFF


# ------------------------------------------------------------
# Stage 3: Runtime
# ------------------------------------------------------------

# Do not inherit Launchpad in production.
# ros-core provides a smaller starting point than ros-base.
#
# Additional runtime dependencies are resolved from the
# project's ROS manifests.
FROM ros:lyrical-ros-core-resolute AS runtime
LABEL org.opencontainers.image.title="ARCTOS"

SHELL ["/bin/bash", "-c"]

WORKDIR /workspace

# The runtime must use the same system Python version and
# compatible ROS installation as the builder.
ENV VIRTUAL_ENV="/opt/venv" \
    PATH="/opt/venv/bin:${PATH}"

# Resolve execution dependencies without permanently copying
# application source code into the runtime image.
RUN --mount=type=bind,source=src,target=/tmp/ros-src,readonly \
    apt-get update \
    && apt-get install -y --no-install-recommends \
        python3-rosdep \
    && if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then \
        rosdep init; \
    fi \
    && rosdep update --rosdistro "${ROS_DISTRO}" \
    && rosdep install \
        --from-paths /tmp/ros-src \
        --ignore-src \
        --rosdistro "${ROS_DISTRO}" \
        --dependency-types exec \
        -y \
    && rm -rf /var/lib/apt/lists/*

# Copy the production Python environment from the builder.
# Development-only uv dependencies are excluded.
COPY --from=builder \
    /opt/venv/ \
    /opt/venv/

# Copy installed ROS application artifacts only.
# Do not copy compilers, build directories, or source code.
COPY --from=builder \
    /workspace/install/ \
    /workspace/install/

# Install standardized environment activation and container
# startup infrastructure.
#
# The runtime stage does not inherit the development image,
# but uses the same environment activation contract.
COPY --chmod=755 \
    ./scripts/launchpad-env.sh \
    /usr/local/bin/launchpad-env.sh

COPY --chmod=755 \
    ./scripts/liftoff.sh \
    /usr/local/bin/liftoff

# ------------------------------------------------------------
# Container startup contract
# ------------------------------------------------------------
#
# ENTRYPOINT prepares the ROS environment and executes
# the application command supplied by CMD or Compose.
#
# Project developers should normally leave this unchanged.
#
# Example Compose commands:
#   ["ros2", "launch", "arctos_bringup", "bringup_launch.py", "mode:=sim"]
#
# exec in the entrypoint script allows application processes
# to receive container shutdown signals directly.
ENTRYPOINT ["/usr/local/bin/liftoff"]

# Command-neutral runtime default.
# Individual projects should configure their application
# command through Compose or CMD.
CMD ["bash"]
