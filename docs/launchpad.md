# BURC Launchpad developer reference

This reference accompanies the Launchpad tooling in this checkout. See the [repository README](../README.md) for contributor onboarding and the [starter application guide](starter-application.md) for the included example.

## Operating environments

| Environment | Requirements and scope |
| --- | --- |
| Supported development workflow | Linux containers with ROS 2 Lyrical, Python 3.14, and a C++20 build. Use Docker Engine on Linux or Docker Desktop in Linux-container mode on macOS. |
| Windows | Use a WSL 2 Linux shell with Docker integration if developing on Windows. The repository supplies Bash recipes and no native Windows setup. The workflow does not validate Windows hosts. |
| Automated validation | GitHub Actions uses Linux runners for the software gate and native Linux `amd64` and `arm64` runners for production builds and smoke tests. |
| Physical CAN | The SocketCAN adapter requires a Linux kernel and a configured CAN interface visible to the application process. A passing container preflight or simulation does not establish physical hardware compatibility. |

Install Git, Bash, Make, Python 3.9 or newer, and Docker with the `docker compose` plugin on your host. Start Docker and ensure your user can access its daemon. Configure a Git author name and email before running host preflight. You also need network access to pull images and resolve dependencies. Authenticate to GitHub Container Registry (GHCR) if an image requires credentials. VS Code with the Dev Containers extension is optional. The ROS, Python, and C++ toolchains are supplied inside the development environment.

## Development workflow

From the checkout root, run `make preflight`, `make setup`, `make build`, and `make ci`. Use `make sim` to run the starter application after building.

For VS Code, open the project root and choose **Dev Containers: Reopen in Container**. The configuration attaches to Compose service `dev` at `/workspace`, selects `/opt/venv/bin/python`, and requests Python, Pylance, Python Debugger, Ruff, and C/C++ extensions. Run `make preflight` in the integrated Bash terminal to inspect the ROS and language toolchains. Closing the Dev Container stops its Compose environment. From the host, `docker compose up -d dev` restarts an already provisioned service.

Compose mounts the checkout at `/workspace` and persists `/opt/venv` in the `python_env` named volume. You can edit files on the host or in the container. Source edits do not require an image rebuild. Rebuild the ROS workspace before testing installed code or launching after a change.

Compose uses its normal project-name resolution. With no override, the checkout directory name scopes containers, networks, and volumes. This lets differently named checkouts coexist. If you set `COMPOSE_PROJECT_NAME`, keep it consistent across Compose-backed commands for that checkout.

## Make command reference

Run these commands from the repository root. On the host, container-backed recipes use `docker compose exec -T dev` and require a running `dev` service unless the target starts it. Inside the Dev Container, they invoke the same `liftoff` wrapper directly. The wrapper sources the ROS underlay, activates the project virtual environment, and sources the installed ROS overlay when present.

| Command | Behavior |
| --- | --- |
| `make` or `make help` | Print the built-in command summary. |
| `make preflight` | Check Git and host Docker readiness or inspect ROS, Python, C++, and CAN userspace tooling in the Dev Container. Failures return a nonzero status. |
| `make setup` | On the host, build and start `dev` with Compose. Synchronize locked Python dependencies and update and install ROS dependencies in the container. Workspace compilation is a separate step. |
| `make format` | Apply Ruff formatting to Python and clang-format to C/C++ files under `src/`. Ruff scans `src/`, `scripts/`, and `tests/`. |
| `make fix` | Apply Ruff’s safe automatic Python lint fixes to `src/`, `scripts/`, and `tests/`. |
| `make format-check` | Check Ruff and clang-format formatting without editing source files. |
| `make lint` | Run Ruff lint and Pyright. |
| `make analyze` | Run clang-tidy against compilation databases from `make build`. Defaults to two workers. Use `make analyze LAUNCHPAD_ANALYSIS_JOBS=1` to reduce memory use. |
| `make check` | Run `format-check` and `lint`. Run `analyze` or `ci` for C/C++ static analysis. |
| `make build` | Build and install the ROS workspace with colcon, using a merged install, CMake testing enabled, and compilation database export. |
| `make test` | Run pytest with `-m "not hardware"`, then run CMake package tests through colcon. Build first. |
| `make run` or `make sim` | Launch `arctos_bringup/bringup_launch.py` with `mode:=sim`. Build first. |
| `make run-hardware` | Launch with `mode:=hardware`. The starter’s Python composition root raises `NotImplementedError` until the project implements hardware support. |
| `make clean` | Delete generated `build/`, `install/`, and `log/`, including local build and test diagnostics. |
| `make update-platform` | Host only. Pull the shared platform image, rebuild and recreate `dev`, and run container preflight. |
| `make ci` | Run `build`, `check`, `analyze`, and `test` in sequence. This is the local equivalent of the workflow’s software gate after setup. |

`APP_PACKAGE` and `APP_LAUNCH` in the Makefile select the package and launch file for the run targets. If a project changes those defaults, update its deployment command and production smoke test as well.

## Repository layout

| Path | Responsibility |
| --- | --- |
| `src/arctos_application/` | Python ROS package. Contains the entry point, composition root, lifecycle owner, ROS nodes, services, interfaces, adapters, emulators, and package-local tests. |
| `src/arctos_cpp/` | C++ ROS package. Headers live in `include/arctos_cpp/`, implementations in `src/`, and GoogleTest sources in `test/`. |
| `src/arctos_bringup/` | System-level launch files under `launch/` and project runtime settings under `config/`. CMake installs both directories into the package share directory. |
| `src/arctos_description/` | Robot descriptions, geometry, and alternative model assets installed into the package share directory. |
| `tests/` | Workspace-level Python tests, currently including motor emulation tests under `integration/`. |
| `scripts/` | Environment activation and entry point, setup, preflight, build, C++ quality and test wrappers, platform updater, and production smoke test. |
| `.devcontainer/`, `.vscode/` | VS Code Dev Container configuration and workspace editor settings. |
| `.github/workflows/` | GitHub Actions software validation, production image validation, and publication. |
| `Dockerfile`, `compose.yaml`, `Makefile` | Image stages, local development service, and contributor command interface. |
| `pyproject.toml`, `uv.lock`, `pyrightconfig.json` | Python dependencies, lockfile, Ruff and pytest settings, and Pyright settings. |
| `.clang-format`, `.clang-tidy` | C/C++ formatting and static analysis rules. |
| `build/`, `install/`, `log/` | Generated colcon build files and compilation databases, installed workspace overlay, and command logs. Keep them out of version control. |

## Dependencies

| Dependency | Where to declare it | How to install it |
| --- | --- | --- |
| Third-party Python library | Add or remove it with uv in the Dev Container at `/workspace`. Commit both `pyproject.toml` and `uv.lock`. | `make setup` uses `uv sync --locked --no-install-project`. The production builder also passes `--no-dev`. |
| ROS package or system library resolved by rosdep | Add the dependency key and appropriate build, execution, or test scope to the consuming package’s `package.xml`. For compiled dependencies, add the required CMake discovery and linking. | `make setup` updates rosdep for the configured ROS distribution and installs dependencies for the source packages with `--ignore-src`. |
| Shared platform tool | Propose changes to the Launchpad maintainers. | Shared tooling comes from the development base image. Project-specific dependencies belong in the project’s declarations. |

Inside the Dev Container, run `uv add <dependency>` for a runtime library, `uv add --dev <dependency>` for a development-only library, or `uv remove <dependency>` to remove a runtime dependency. Use `uv remove --dev <dependency>` for the development group. Replace the placeholder with the package name. Avoid `pip install` and `uv pip install` for project dependencies because they bypass the lockfile. Declare ROS-provided libraries such as `rclpy` in the ROS manifest. The container uses the system interpreter and exposes ROS Python packages through the sourced underlay. Colcon installs the project’s own ROS packages.

After pulling dependency changes, run `make setup` and `make build`. Apt packages installed through rosdep live in the development container’s filesystem, so rerun setup after container recreation even when the Python volume was retained.

## Quality checks and tests

Ruff formats Python and checks imports, annotations, and other rules configured in `pyproject.toml`. Pyright uses standard checking for the configured `src/` and `scripts/` trees and resolves imports using the container interpreter and ROS paths. Clang-format uses the repository’s C/C++ style. Clang-tidy treats enabled warnings as errors and uses the compilation databases generated by `make build`. It prefers the workspace database and falls back to per-package databases.

| Test category | Where it belongs and how it runs |
| --- | --- |
| Python unit | Place focused tests in the package’s `test/` directory, using `test_*.py` files and `test_*` functions. The starter tests heartbeat counter behavior and virtual CAN delivery, ordering, and closure. |
| C++ unit | Place tests under the package’s `test/` directory and register them in CMake. The existing GoogleTest suite validates sequence tracking independently of ROS. |
| Integration | Put cross-component Python tests in `tests/integration/` and use `@pytest.mark.integration`. The existing suite checks the demonstration driver and emulator’s command encoding and feedback through virtual CAN. |
| End-to-end | Use the registered `e2e` marker for project-level Python scenarios. The supplied production smoke test is a separate shell script that checks package discovery, Python imports, and heartbeat delivery between the two ROS processes. |
| Hardware | Mark Python tests that require a physical robot with `@pytest.mark.hardware`. Run them explicitly against a project-approved fixture. Keep hardware-dependent CMake tests out of the default colcon suite because the pytest marker filter does not apply to them. The starter supplies no hardware test fixture or hardware test suite. |

Pytest discovers tests under `src/` and `tests/` and rejects unregistered markers. Run a specific suite from the Dev Container after building:

```sh
launchpad-pytest -m integration
launchpad-pytest src/arctos_application/test/test_virtual_can.py
```

Once your project has hardware tests and a configured fixture, select the Python hardware suite explicitly with `launchpad-pytest -m hardware`. For CMake test results, see `build/<package>/test_results/` and `build/<package>/Testing/`. Look in `log/` for colcon output.

## Continuous integration and delivery

The [GitHub Actions workflow](../.github/workflows/ci.yaml) runs on pull requests, pushes to `main`, and manual dispatch. It cancels superseded runs for the same workflow and ref.

1. **Software gate.** A Linux runner executes `make preflight`, `make setup`, and `make ci`. The workflow uploads available colcon logs and CMake test results for seven days, prints Compose logs on failure, and tears down the development service and its volumes.
2. **Production validation.** After the software gate, native `amd64` and `arm64` jobs each build the `runtime` target and run `scripts/smoke-test.sh` inside the image. The script verifies that all four starter packages are discoverable, imports `rclpy` and `arctos_application`, and waits for the C++ subscriber to log `Received heartbeat` in simulation.
3. **Publication.** On runs for `main` outside pull request events, each architecture job authenticates with GHCR using `GITHUB_TOKEN` and pushes its validated image under `build-<run-id>-<arch>`. The run ID stays the same across partial reruns, so an architecture job that already passed can contribute its validated image. Once both jobs pass, the publisher combines those images into a multi-architecture manifest and verifies the `sha-<commit>` tag. GHCR receives `main` and `sha-<commit>` tags under `ghcr.io/<lowercase-owner>/<lowercase-repo>`. This step references the validated images directly.

Project maintainers manage Actions and GHCR access for their repository and adapt the smoke test to their deployed application. Pull requests run validation without publishing images. The workflow publishes deployable artifacts. Deployment to a robot is a downstream responsibility.

### Production image

| Stage | Contents and role |
| --- | --- |
| `development` | Extends `ghcr.io/burc-operations-support/launchpad:main`, creates the ROS-compatible `/opt/venv`, and installs the shared activation and entry point scripts. Compose uses this stage with the mounted project checkout. |
| `builder` | Installs locked production Python dependencies and ROS build and execution dependencies, then builds a merged ROS install with CMake testing disabled. |
| `runtime` | Starts from `ros:lyrical-ros-core-resolute`, resolves ROS execution dependencies from project manifests, and copies the builder’s Python environment and installed ROS workspace. It uses installed artifacts without a source checkout or development bind mounts. |

To build and run the starter’s production simulation locally from the host, use the same Docker target as CI and supply the launch command:

```sh
docker build --target runtime --tag arctos-runtime:local .
docker run --rm -it arctos-runtime:local \
  ros2 launch arctos_bringup bringup_launch.py mode:=sim
```

To run a published version, substitute the repository’s lowercase owner and name and the full commit SHA. Use `main` to follow the latest published build, or pin the manifest digest for immutable deployment.

```sh
IMAGE=ghcr.io/your-org/your-robot:sha-your-full-commit-sha
docker pull "$IMAGE"
docker run --rm -it "$IMAGE" ros2 launch arctos_bringup bringup_launch.py mode:=sim
```

The runtime entry point activates ROS and Python, requires the installed overlay, and executes the supplied command. The image defaults to `bash`. Supply an explicit command in deployment and configure robot interfaces, runtime settings, and networking for the target system.

## Platform updates and ownership

From a native host terminal, run:

```sh
make update-platform
make setup
make ci
```

The updater first checks host prerequisites, then pulls the shared platform image, rebuilds and recreates `dev`, and verifies the new toolchain. It preserves the checkout and named volumes. Packages installed directly in the previous container’s filesystem are lost on recreation. Setup restores declared dependencies, and the software gate verifies the resulting environment. Reopen the Dev Container after the update.

| Owner | Responsibilities |
| --- | --- |
| Launchpad maintainers | Maintain the shared base image, container activation contract, template workflows and tooling, and common quality standards. Communicate changes that downstream projects need to adopt. |
| Downstream project maintainers | Maintain robot behavior, dependencies, models, bringup configuration, device protocols, emulation fidelity, hardware tests, and deployment. Review shared template changes and integrate them into the project as needed. |

Updating the base image does not merge newer template files into a project created from GitHub’s template. Review changes to the shared template separately and bring them into the downstream repository through its normal review process.

## Troubleshooting

| Symptom | What to do |
| --- | --- |
| Docker daemon unavailable, Compose missing, or Git identity unset | Start Docker, confirm the current user can access it, and run `make preflight` on the host. Follow the printed remediation before provisioning. |
| Compose says `dev` is stopped | Run `docker compose up -d dev` from the host. Run `make setup` if the service has not been provisioned or needs its declared dependencies restored. |
| Image pull or publication is denied | Check access to the relevant GHCR package. For Actions publication, inspect the job output and the repository’s permissions for publishing to the destination package. |
| uv reports a stale lockfile | Use uv inside the Dev Container to update the dependency declaration and lockfile together, then commit both and rerun `make setup`. |
| rosdep cannot resolve a dependency | Check the manifest key, dependency scope, and availability for ROS 2 Lyrical. Fix the declaration or arrange a supported source with the project maintainers, then rerun setup. |
| ROS cannot find a package, executable, or recently changed asset | Run `make build`, then retry the Make target. For a Bash session opened before the build, run `source /usr/local/bin/launchpad-env.sh` inside the Dev Container to load the new overlay. |
| CMake reports stale paths or analysis cannot find its database | Run `make build` to regenerate compile commands. For stale artifacts after a toolchain or package change, save any needed logs, run `make clean`, and rebuild. If analysis is short on memory, use `make analyze LAUNCHPAD_ANALYSIS_JOBS=1`. |
| Hardware mode reports that physical hardware is unconfigured | Use `make sim` to exercise the starter application. For a downstream hardware implementation, confirm that the required interface is visible and up in the application’s Linux network namespace and that the adapter uses the project’s device protocol. |
| The production container starts Bash or exits immediately | Supply the explicit `ros2 launch` command shown above. If startup reports a missing overlay, check that the image was built from the `runtime` target and that no mount hides `/workspace/install`. |

## Attribution

Launchpad template and infrastructure authored by Cole H. Shaigec and maintained by the Boston University Robotics Club. The included ROS package manifests declare Apache-2.0.
