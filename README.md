![CI/CD](https://github.com/BURC-Operations-Support/launchpad-template/actions/workflows/ci.yaml/badge.svg)
![ROS 2](https://img.shields.io/badge/ROS_2-Lyrical-blue)
![Python](https://img.shields.io/badge/Python-3.14-blue)
![C++](https://img.shields.io/badge/C%2B%2B-20-blue)
![Architecture](https://img.shields.io/badge/Architecture-amd64%20%7C%20arm64-lightgrey)
# BURC Launchpad

Launchpad is the Boston University Robotics Club’s standard platform for developing, testing, and delivering robotics software. It gives each project the same containerized ROS 2 toolchain, Make commands, quality checks, and image publication workflow. The template includes a small Python and C++ application that exercises the path from source code to a runnable production image.

Use the template to start a project with working build, test, and delivery infrastructure. Keep robot behavior in testable services, use ROS nodes to connect those services to the rest of the system, and select external dependencies at startup. The examples illustrate these conventions and assume familiarity with ROS 2 when extending the application.

## Platform capabilities

Launchpad provides a standardized robotics software development lifecycle, from repository creation to deployable production artifacts.

| Capability | Platform provision |
| --- | --- |
| Development environment | Containerized ROS 2 Lyrical, Python 3.14 and C++20 toolchain |
| Dependency management | Locked Python dependencies and ROS dependency resolution |
| Developer tooling | Integrated formatting, linting, type checking, static analysis and debugging |
| Application architecture | Composition roots, dependency injection and separation of ROS infrastructure from application logic |
| Hardware-independent development | CAN transport abstraction, virtual transport and device emulation |
| Automated testing | Python and C++ unit tests, integration tests and production smoke tests |
| Continuous integration | Automated software quality gates through GitHub Actions |
| Continuous delivery | Native AMD64 and ARM64 production builds and GHCR publication |
| Production packaging | Multi-stage Docker images separating development tools from deployed applications |
| Developer onboarding | Standardized Make commands, environment diagnostics and VS Code Dev Container integration |

These capabilities are supplied through a common platform rather than independently implemented by each robotics project.

## Design philosophy

Robotics projects should spend their engineering effort on robot behavior, perception, planning, control and hardware integration rather than repeatedly constructing development environments and software delivery infrastructure.

Launchpad is deliberately opinionated. It establishes common engineering conventions, reproducible environments and automated quality gates across BURC projects while allowing individual teams to implement robot-specific functionality.

Its design prioritizes:

- Reproducible development and production environments.
- Consistent engineering practices across project teams.
- Hardware-independent development and automated validation.
- Low onboarding friction for inexperienced contributors.
- Explicit dependency management and application composition.
- Traceable, automated software delivery.

## Operating environments

| Environment | Requirements and scope |
| --- | --- |
| Supported development workflow | Linux containers with ROS 2 Lyrical, Python 3.14, and a C++20 build. Use Docker Engine on Linux or Docker Desktop in Linux-container mode on macOS. |
| Windows | Use a WSL 2 Linux shell with Docker integration if developing on Windows. The repository supplies Bash recipes and no native Windows setup. The workflow does not validate Windows hosts. |
| Automated validation | GitHub Actions uses Linux runners for the software gate and native Linux `amd64` and `arm64` runners for production builds and smoke tests. |
| Physical CAN | The SocketCAN adapter requires a Linux kernel and a configured CAN interface visible to the application process. A passing container preflight or simulation does not establish physical hardware compatibility. |

Install Git, Bash, Make, Python 3.9 or newer, and Docker with the `docker compose` plugin on your host. Start Docker and ensure your user can access its daemon. Configure a Git author name and email before running host preflight. You also need network access to pull images and resolve dependencies. Authenticate to GitHub Container Registry (GHCR) if an image requires credentials. VS Code with the Dev Containers extension is optional. The ROS, Python, and C++ toolchains are supplied inside the development environment.

## Quickstart

1. Open the [BURC Launchpad template on GitHub](https://github.com/BURC-Operations-Support/launchpad-template). Choose **Use this template → Create a new repository** and create the project repository in the appropriate organization.
2. Clone **your new repository** and enter its root. Replace the example owner and repository values with the ones shown on GitHub.

   ```sh
   git clone https://github.com/YOUR-ORG/YOUR-ROBOT.git
   cd YOUR-ROBOT
   make liftoff PROJECT=arctos
   make preflight
   ```

   Choose your own lowercase project identifier. For example, `PROJECT=arctos` defaults to the display name **Arctos**. Add `DISPLAY_NAME="ARCTOS"` to override it or `DRY_RUN=1` to preview the changes. Use lowercase letters, digits, and single underscores between groups, starting with a letter. Python keywords and the template prefix `robot` are reserved.

   Project commands use 🚀 by default. To pick a different icon, run `make liftoff PROJECT=arctos DISPLAY_NAME="ARCTOS" ICON="🦾"` in place of the initialization command above. `ICON` accepts single-line text, including emoji sequences. Launchpad preflight and other shared platform commands retain their branding.

   Liftoff requires a clean Git working tree and runs once per project. It renames the template packages, updates project metadata, and replaces this README with a project starter README. The developer reference and starter application guide remain in `docs/`. Dry run lists planned changes, skipped optional transformations, and package references that need review. Review the resulting changes and commit `.launchpad-project.json`, which records the project identifier, display name, and icon.

   Liftoff moves tracked assets with their packages. It updates recognized references such as `package://` URIs in supported robotics text formats. Binary assets, simulator model names, and unrecognized references are preserved for review.

   Follow any `[FAIL]` remediation and rerun preflight. The host warning that the container toolchain has yet to be inspected is expected before provisioning.
3. In the same host terminal, build and start the Compose development service, install dependencies, and compile the workspace.

   ```sh
   make setup
   make build
   ```

4. Run the example in simulation. Look for Python heartbeat messages and C++ `Received heartbeat` messages. Press **Ctrl+C** to stop the launch.

   ```sh
   make sim
   ```

5. Run the full software gate before opening a pull request.

   ```sh
   make ci
   ```

   For a shorter test-only run after building, use `make test`.
6. For VS Code, open the project root and choose **Dev Containers: Reopen in Container**. The configuration attaches to Compose service `dev` at `/workspace`, selects `/opt/venv/bin/python`, and requests Python, Pylance, Python Debugger, Ruff, and C/C++ extensions. Run `make preflight` in the integrated Bash terminal to inspect the ROS and language toolchains. Closing the Dev Container stops its Compose environment. From the host, `docker compose up -d dev` restarts an already provisioned service.

Compose mounts the checkout at `/workspace` and persists `/opt/venv` in the `python_env` named volume. You can edit files on the host or in the container. Source edits do not require an image rebuild. Rebuild the ROS workspace before testing installed code or launching after a change.

## Recovering from an interrupted Liftoff

Liftoff requires a clean Git checkout and may leave a partially initialized tree if interrupted during writes. An empty `.launchpad-project.json` is an interruption marker. Wait for the initializer to exit before inspecting the tree.

Use `git status --short --untracked-files=all` and `git diff HEAD` to review the changes. Save any work you want to keep outside the checkout. The safest recovery is a fresh checkout of the same template revision. To reuse this checkout, restore the affected tracked paths from the pre-Liftoff commit with `git restore --source=HEAD --staged --worktree -- <reviewed-paths>` if `HEAD` still points to that commit. Remove only the new paths and marker confirmed to be from the interrupted run. Check that the tree is clean before retrying. Removing the marker alone does not undo package renames or metadata changes.

## Reference

- [Launchpad developer reference](docs/launchpad.md) covers the Make interface, IDE setup, dependency management, CI/CD, production execution, platform updates, and troubleshooting.
- [Starter application](docs/starter-application.md) covers heartbeat communication, virtual CAN, and the limits of the example.
