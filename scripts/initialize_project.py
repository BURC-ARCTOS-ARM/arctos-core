"""Initialize a downstream project from a clean BURC Launchpad checkout."""

from __future__ import annotations

import json
import keyword
import os
import re
import shlex
import string
import subprocess
import sys
import unicodedata
from dataclasses import dataclass
from pathlib import Path
from xml.sax.saxutils import escape as xml_escape

PACKAGES = ("robot_application", "robot_cpp", "robot_bringup", "robot_description")
PACKAGE_NAME = "(?:" + "|".join(PACKAGES) + ")"
PACKAGE_TOKEN = re.compile(rf"\b{PACKAGE_NAME}\b")
ASSET_REFERENCE = re.compile(
    r"(?P<prefix>"
    r"package://|"
    r"\$\(\s*(?:find|find-pkg-share|find-pkg-prefix)\s+|"
    r"\b(?:package|package_name|pkg)\s*[\x22']?\s*[:=]\s*[\x22']?|"
    r"<package>\s*|"
    r"<robot\s+name\s*=\s*[\x22']"
    r")(?P<package>" + PACKAGE_NAME + r")\b|"
    r"\b(?P<interface>" + PACKAGE_NAME + r")(?=/(?:msg/|srv/|action/)?[A-Z]\w*)"
)
MARKER = Path(".launchpad-project.json")
DEFAULT_ICON = "🚀"
PROJECT_HEADINGS = {
    Path("Makefile"): (
        (r"\n%b%s Command Reference%b\n", '"$(BOLD)$(ORANGE)" '),
        (r"\n%b%s Application (simulation)%b\n", '"$(BOLD)$(ORANGE)" '),
        (r"\n%b%s Application (hardware)%b\n", '"$(BOLD)$(ORANGE)" '),
        (r"\n%b%s Tests%b\n", '"$(BOLD)$(ORANGE)" '),
    ),
    Path("scripts/build.sh"): ((r"\n%b%s Build%b\n", '"${BOLD}${ORANGE}" '),),
    Path("scripts/cpp-lint.sh"): ((r"\n\033[1;38;5;208m%s C/C++ Static Analysis\033[0m\n", ""),),
    Path("scripts/cpp-test.sh"): ((r"\n\033[1;38;5;208m%s C/C++ Tests\033[0m\n", ""),),
    Path("scripts/smoke-test.sh"): ((r"\n\033[1;38;5;208m%s Production Smoke Test\033[0m\n", ""),),
}
PROJECT_TITLES = (
    ("Makefile", "BURC Launchpad — Project Makefile", "Project Makefile"),
    ("Makefile", "BURC Launchpad Template Makefile", "Contributor commands"),
    ("Dockerfile", "BURC Launchpad Template", "Container build"),
    ("pyproject.toml", "BURC Launchpad Template pyproject.toml", "Python project configuration"),
    (".dockerignore", "BURC Launchpad Template — .dockerignore", "Docker build context exclusions"),
    (".gitignore", "BURC Launchpad Template — .gitignore", "Git ignore rules"),
    (
        "src/robot_bringup/package.xml",
        "BURC Launchpad Bringup Package Manifest",
        "Bringup manifest",
    ),
    ("src/robot_cpp/package.xml", "BURC Launchpad C++ Package Manifest", "C++ manifest"),
    (
        "src/robot_description/CMakeLists.txt",
        "BURC Launchpad Robot Description",
        "Robot description package",
    ),
    (
        "src/robot_application/robot_application/__main__.py",
        "BURC Launchpad — Application Entry Point",
        "Application entry point",
    ),
    (
        "src/robot_application/robot_application/application.py",
        "BURC Launchpad — Application",
        "Application",
    ),
)
LIFTOFF_HELP = r"""	@printf '  make liftoff          Initialize a clean template checkout on the host\n'
	@printf '    PROJECT=<id> is required. DISPLAY_NAME overrides the generated name.\n'
	@printf '    ICON sets the project icon (default: 🚀).\n'
	@printf '    DRY_RUN=1 previews changes. DRY_RUN=0 (default) applies them.\n'
	@printf '    make liftoff PROJECT=arctos\n'
	@printf '    make liftoff PROJECT=arctos DISPLAY_NAME="ARCTOS" DRY_RUN=1\n'
	@printf '    make liftoff PROJECT=arctos DISPLAY_NAME="ARCTOS" ICON="🦾"\n'
"""
ROOT_FILES = {
    Path("Dockerfile"),
    Path("Makefile"),
    Path("README.md"),
    Path("docs/launchpad.md"),
    Path("docs/starter-application.md"),
    Path("pyproject.toml"),
    Path("pyrightconfig.json"),
    Path("scripts/smoke-test.sh"),
}
PACKAGE_TEXT = {
    ".action",
    ".cfg",
    ".config",
    ".dae",
    ".gltf",
    ".idl",
    ".ini",
    ".json",
    ".launch",
    ".msg",
    ".rviz",
    ".sdf",
    ".srv",
    ".srdf",
    ".toml",
    ".txt",
    ".urdf",
    ".xacro",
    ".world",
    ".xml",
    ".yaml",
    ".yml",
}
SOURCE_TEXT = {".c", ".cc", ".cmake", ".cpp", ".cxx", ".h", ".hpp", ".md", ".py"}
STARTER_TEST = Path("tests/integration/test_motor_emulation.py")
METADATA_FILES = {
    Path(".devcontainer/devcontainer.json"),
    Path("compose.yaml"),
    Path("uv.lock"),
}
REQUIRED_PACKAGE_METADATA: dict[Path, tuple[str, ...]] = {
    Path("src", package, "package.xml"): (f"<name>{package}</name>",) for package in PACKAGES
}
REQUIRED_PACKAGE_METADATA[Path("src/robot_bringup/package.xml")] += (
    "<exec_depend>robot_application</exec_depend>",
    "<exec_depend>robot_cpp</exec_depend>",
)
REQUIRED_PACKAGE_METADATA[Path("src/robot_application/setup.py")] = (
    'PACKAGE_NAME = "robot_application"',
    "heartbeat = robot_application.__main__:main",
)
REQUIRED_PACKAGE_METADATA.update(
    {
        Path("Makefile"): ("APP_PACKAGE := robot_bringup\n",),
        Path("Dockerfile"): (
            '"robot_application", "heartbeat"',
            '"robot_bringup", "bringup_launch.py"',
        ),
        Path("pyproject.toml"): ('"src/robot_application"',),
        Path("pyrightconfig.json"): ('"src/robot_application"',),
        Path("src/robot_application/setup.cfg"): (
            "script_dir=$base/lib/robot_application",
            "install_scripts=$base/lib/robot_application",
        ),
        Path("src/robot_bringup/launch/bringup_launch.py"): (
            'package="robot_application"',
            'package="robot_cpp"',
        ),
        Path("src/robot_bringup/CMakeLists.txt"): ("project(robot_bringup LANGUAGES NONE)",),
        Path("src/robot_cpp/CMakeLists.txt"): ("project(robot_cpp LANGUAGES CXX)",),
        Path("src/robot_description/CMakeLists.txt"): (
            "project(robot_description LANGUAGES NONE)",
        ),
        Path("src/robot_cpp/include/robot_cpp/application.hpp"): ("namespace robot_cpp",),
        Path("src/robot_application/robot_application/__main__.py"): (
            "from robot_application.application import Application",
        ),
        Path("scripts/smoke-test.sh"): (
            "import robot_application",
            "ros2 launch robot_bringup bringup_launch.py mode:=sim",
        ),
        STARTER_TEST: ("from robot_application.adapters.motor import MotorDriver",),
    }
)
REQUIRED_FILES = (
    ROOT_FILES
    | METADATA_FILES
    | REQUIRED_PACKAGE_METADATA.keys()
    | {
        Path("src/robot_application/resource/robot_application"),
        Path("src/robot_application/robot_application/__init__.py"),
    }
)


@dataclass(frozen=True)
class Change:
    source: Path
    destination: Path
    updated: bytes | None
    details: list[str]


@dataclass(frozen=True)
class MetadataRule:
    old: str
    new: str
    required: bool = True
    expected_count: int = 1
    replace_file: bool = False


def project_values(project: str, display: str) -> tuple[str, str]:
    if not re.fullmatch(r"[a-z][a-z0-9]*(?:_[a-z0-9]+)*", project) or keyword.iskeyword(project):
        raise ValueError(
            "Use PROJECT with lowercase letters, digits, and single underscores "
            "between groups, starting with a letter. Python keywords are reserved."
        )
    if project == "robot":
        raise ValueError("PROJECT=robot is reserved for the Launchpad template.")
    display = display or project.replace("_", " ").title()
    if not display.strip() or not display.isprintable():
        raise ValueError("DISPLAY_NAME must contain visible text on a single line.")
    return project, display


def project_icon(icon: str) -> str:
    icon = icon or DEFAULT_ICON
    # Emoji sequences can contain zero-width joiners and Unicode tag characters.
    visible = [
        char for char in icon if char != "\u200d" and not "\U000e0020" <= char <= "\U000e007f"
    ]
    if not all(char.isprintable() for char in visible) or not any(
        unicodedata.category(char)[0] in "LNPS" for char in visible
    ):
        raise ValueError(
            "ICON must contain visible text on a single line without control characters."
        )
    return icon


def git(root: Path, *args: str) -> bytes:
    result = subprocess.run(
        ["git", *args],
        cwd=root,
        env={**os.environ, "GIT_OPTIONAL_LOCKS": "0"},
        capture_output=True,
        check=False,
    )
    if result.returncode:
        raise ValueError(result.stderr.decode(errors="replace").strip())
    return result.stdout


def markdown_text(value: str) -> str:
    return "".join(f"&#{ord(char)};" if char in string.punctuation else char for char in value)


def project_readme(display: str, icon: str) -> str:
    return f"""# {markdown_text(icon)} {markdown_text(display)}

A Boston University Robotics Club (BURC) robotics project, powered by BURC Launchpad.

## Project overview

- **Purpose and scope** — Describe the robot, its users, and what the team plans to build.
- **Subsystems and deployment** — Record the planned hardware, software responsibilities, and deployment environment.

## Contributor quickstart

Clone this project repository and open its root. Install the host prerequisites in the
[Launchpad developer reference](docs/launchpad.md), then run:

```sh
make preflight
make setup
make build
make sim
```

Use `make help` for the command reference and `make ci` to run the software checks
before opening a pull request. Follow the developer reference to attach VS Code to
the development container.

## Current implementation

The [starter application](docs/starter-application.md) is a replaceable demonstration
of ROS 2 heartbeat communication and virtual motor emulation. Robot hardware is
unconfigured, model directories are empty, and bringup does not start a physics simulator.

## Maintainers

Boston University Robotics Club · burobotclub@gmail.com.
Record the project lead and subsystem owners here as the team assigns them.
"""


def metadata_rules(project: str, display: str, icon: str) -> dict[Path, list[MetadataRule]]:
    quoted = json.dumps(display, ensure_ascii=False)
    distribution = project.replace("_", "-")
    docker_title = display.replace("\\", "\\\\").replace('"', '\\"').replace("$", "\\$")
    rules = {
        Path(".devcontainer/devcontainer.json"): [
            MetadataRule('"name": "BURC Launchpad"', f'"name": {quoted}')
        ],
        Path("Dockerfile"): [
            MetadataRule(
                'LABEL org.opencontainers.image.title="BURC Launchpad"',
                f'LABEL org.opencontainers.image.title="{docker_title}"',
                expected_count=2,
            ),
        ],
        Path("pyproject.toml"): [
            MetadataRule('name = "burc-launchpad-template"', f'name = "{distribution}"'),
            MetadataRule(
                'description = "Standardized ROS2 project template for BURC"',
                "description = " + json.dumps(f"ROS 2 workspace for {display}", ensure_ascii=False),
                required=False,
            ),
        ],
        Path("uv.lock"): [
            MetadataRule('name = "burc-launchpad-template"', f'name = "{distribution}"')
        ],
        Path("README.md"): [
            MetadataRule("# BURC Launchpad\n", project_readme(display, icon), replace_file=True),
        ],
        Path("docs/launchpad.md"): [
            MetadataRule(
                "launchpad-runtime:local",
                f"{project}-runtime:local",
                required=False,
                expected_count=2,
            ),
        ],
        Path("src/robot_description/README.md"): [
            MetadataRule("# Robot Description", f"# {markdown_text(display)} Robot Description")
        ],
        Path("src/robot_application/setup.py"): [
            MetadataRule(
                '"BURC Launchpad example Python application"',
                json.dumps(f"{display} Python application", ensure_ascii=False),
                required=False,
            )
        ],
    }
    brand = shlex.quote(f"{icon} {display}")
    for path, headings in PROJECT_HEADINGS.items():
        operand = brand.replace("$", "$$") if path == Path("Makefile") else brand
        for heading, leading_arguments in headings:
            prefix = f"printf '{heading}' {leading_arguments}"
            old = f"{prefix}'{DEFAULT_ICON} BURC Launchpad'"
            new = f"{prefix}{operand}"
            if "Command Reference" in heading:
                old += ' "$(RESET)"'
                new += " \"$(RESET)\"\n\t@printf 'Powered by BURC Launchpad\\n'"
            rules.setdefault(path, []).append(MetadataRule(old, new))
    rules[Path("Makefile")].append(
        MetadataRule(
            LIFTOFF_HELP,
            "\t@printf '  make liftoff          One-time template initializer (already complete)\\n'\n",
        )
    )

    for package, old, description in (
        ("robot_application", "BURC Launchpad example Python application", "Python application"),
        ("robot_cpp", "BURC Launchpad example C++ application", "C++ application"),
        ("robot_bringup", "BURC Launchpad system bringup", "system bringup"),
        (
            "robot_description",
            "Scaffolding for robot descriptions and model assets in BURC Launchpad.",
            "scaffolding for robot descriptions and model assets.",
        ),
    ):
        rules[Path("src", package, "package.xml")] = [
            MetadataRule(old, f"{xml_escape(display)} {description}", required=False)
        ]

    # These titles describe project-owned files. Their original author credits remain.
    for file, old, title in PROJECT_TITLES:
        rules.setdefault(Path(file), []).append(
            MetadataRule(old, f"{project} — {title}", required=False)
        )
    return rules


def plan_content(
    file: Path,
    source: Path,
    names: dict[str, str],
    rules: list[MetadataRule],
    in_package: bool,
    warnings: list[str],
) -> tuple[bytes | None, list[str]]:
    required_text = source in REQUIRED_FILES or any(rule.required for rule in rules)
    suffix = source.suffix.lower()
    supported = required_text or not in_package or suffix in PACKAGE_TEXT | SOURCE_TEXT
    original = file.read_bytes()
    try:
        content = original.decode("utf-8")
    except UnicodeDecodeError:
        content = None
    if content is None or "\0" in content or not supported:
        if required_text:
            raise ValueError(f"Expected UTF-8 template text: {source}")
        references = sorted(name for name in names if name.encode() in original)
        if references:
            warnings.append(
                f"{source}: kept unsupported or non-text content unchanged "
                f"(possible references: {', '.join(references)}). Review manually."
            )
        return None, []

    for expected in REQUIRED_PACKAGE_METADATA.get(source, ()):
        if not re.search(re.escape(expected) + (r"\b" if expected[-1].isalnum() else ""), content):
            raise ValueError(
                f"Expected template metadata is missing in {source}: {expected.rstrip()!r}"
            )

    # Report references before inserting user-provided branding or renamed tokens.
    # Asset settings can also contain ROS topic and parameter names such as
    # robot_description, so only rewrite recognized reference forms in those files.
    if in_package and not required_text and suffix not in SOURCE_TEXT:
        references = list(ASSET_REFERENCE.finditer(content))
        replaced_spans = {
            match.span("package" if match["package"] else "interface") for match in references
        }
        unresolved = sorted(
            {
                match[0]
                for match in PACKAGE_TOKEN.finditer(content)
                if match.span() not in replaced_spans
            }
        )
        if unresolved:
            warnings.append(
                f"{source}: kept unrecognized package-name occurrences "
                f"({', '.join(unresolved)}). Check whether they are package references."
            )
        updated, count = ASSET_REFERENCE.subn(
            lambda match: (match["prefix"] or "") + names[match["package"] or match["interface"]],
            content,
        )
    else:
        updated, count = PACKAGE_TOKEN.subn(lambda match: names[match[0]], content)
    details = [f"rename {count} package reference(s)"] if count else []

    replacements = {}
    for rule in rules:
        count = updated.count(rule.old)
        anchor = rule.old.splitlines()[0].strip()
        if count != rule.expected_count:
            if rule.required:
                raise ValueError(
                    f"Expected template metadata is missing or ambiguous in {source}: "
                    f"{anchor!r} (expected {rule.expected_count}, found {count})"
                )
            warnings.append(
                f"{source}: skipped optional transformation {anchor!r} "
                f"(expected {rule.expected_count}, found {count})."
            )
            continue
        if rule.replace_file:
            return rule.new.encode("utf-8"), ["replace template onboarding with the project README"]
        replacements[rule.old] = rule.new
        details.append(f"customize {anchor!r}")
    if replacements:
        # Apply rules to the template text only, even when a display name looks like an anchor.
        pattern = "|".join(re.escape(anchor) for anchor in replacements)
        updated = re.sub(pattern, lambda match: replacements[match[0]], updated)
    return (updated.encode("utf-8") if updated != content else None), details


def plan(root: Path, project: str, display: str, icon: str) -> tuple[list[Change], list[str]]:
    if git(root, "rev-parse", "--show-prefix").strip():
        raise ValueError("Run Liftoff from the root of the template checkout.")
    marker = root / MARKER
    if os.path.lexists(marker):
        if not marker.is_symlink() and marker.is_file() and marker.stat().st_size == 0:
            raise ValueError(
                f"Initialization is in progress or interrupted ({MARKER}). "
                "See the template README for manual Git recovery (git show HEAD:README.md)."
            )
        raise ValueError(f"This checkout is already initialized ({MARKER}).")
    if git(root, "status", "--porcelain=v1", "--untracked-files=all", "--ignore-submodules=none"):
        raise ValueError("Liftoff requires a clean Git working tree, including untracked files.")

    index_entries = git(root, "ls-files", "-v", "-z").split(b"\0")
    if any(entry and (entry[:1].islower() or entry.startswith(b"S ")) for entry in index_entries):
        raise ValueError("Git has assume-unchanged or skip-worktree entries. Use a full checkout.")
    tracked = {Path(os.fsdecode(entry[2:])) for entry in index_entries if entry}
    rules = metadata_rules(project, display, icon)
    if missing := REQUIRED_FILES - tracked:
        raise ValueError(f"Expected tracked template file is missing: {min(missing)}")
    if (
        missing_required := {
            path for path, file_rules in rules.items() if any(rule.required for rule in file_rules)
        }
        - tracked
    ):
        raise ValueError(f"Expected tracked template file is missing: {min(missing_required)}")

    names = {package: project + package.removeprefix("robot") for package in PACKAGES}
    if (root / "src").is_symlink() or not (root / "src").is_dir():
        raise ValueError("Expected a regular src directory.")
    for parent, new_names in ((root, [MARKER.name]), (root / "src", names.values())):
        existing = {item.name.casefold() for item in parent.iterdir()}
        for name in new_names:
            if name.casefold() in existing:
                raise ValueError(f"Destination already exists: {(parent / name).relative_to(root)}")
            if len(os.fsencode(name)) > os.pathconf(parent, "PC_NAME_MAX"):
                raise ValueError(f"Destination name is too long: {name}")

    changes = []
    warnings = [
        f"{path}: skipped optional transformations because the file is not tracked."
        for path in sorted(rules.keys() - tracked)
    ]
    destinations: dict[str, Path] = {}
    name_limit = os.pathconf(root / "src", "PC_NAME_MAX")
    path_limit = os.pathconf(root / "src", "PC_PATH_MAX")
    package_roots = {("src", package) for package in PACKAGES}
    for source in sorted(tracked):
        in_package = len(source.parts) > 2 and source.parts[:2] in package_roots
        transform = in_package or source in ROOT_FILES or source in rules or source == STARTER_TEST
        check_only = source == Path("compose.yaml") or (
            source.is_relative_to("tests/integration") and source.suffix == ".py"
        )
        if not (transform or check_only):
            continue
        file = root / source
        if not file.is_file() or any(
            (root / part).is_symlink() for part in (source, *source.parents)
        ):
            raise ValueError(f"Expected a regular template file: {source}")
        if not transform:
            tokens = sorted(
                set(PACKAGE_TOKEN.findall(file.read_bytes().decode("utf-8", "replace")))
            )
            if tokens:
                warnings.append(
                    f"{source}: references outside the transformation scope "
                    f"({', '.join(tokens)}). Update manually."
                )
            continue
        destination = (
            Path(*(names.get(part, part) for part in source.parts)) if in_package else source
        )
        if in_package and any(
            token in part and part != token for part in source.parts[2:] for token in names
        ):
            warnings.append(f"{source}: kept a composite asset name. Review filename references.")
        if len(os.fsencode(root / destination)) >= path_limit:
            raise ValueError(f"Destination path is too long: {destination}")
        for new_path in (destination, *destination.parents):
            old_path = Path(*source.parts[: len(new_path.parts)])
            if len(os.fsencode(new_path.name)) > name_limit:
                raise ValueError(f"Destination name is too long: {new_path}")
            key = str(new_path).casefold()
            if destinations.setdefault(key, old_path) != old_path:
                raise ValueError(f"Multiple paths map to destination: {new_path}")
        updated, details = plan_content(
            file, source, names, rules.get(source, []), in_package, warnings
        )
        if destination != source or updated is not None:
            changes.append(Change(source, destination, updated, details))
    return changes, warnings


def apply_changes(root: Path, changes: list[Change]) -> None:
    old_dirs = set()
    for change in changes:
        source, destination = root / change.source, root / change.destination
        if change.source != change.destination:
            destination.parent.mkdir(parents=True, exist_ok=True)
            source.rename(destination)
            old_dirs.update(
                directory
                for directory in source.parents
                if directory != root / "src" and root / "src" in directory.parents
            )
        if change.updated is not None:
            destination.write_bytes(change.updated)

    for directory in sorted(old_dirs, key=lambda path: (-len(path.parts), path)):
        if not any(directory.iterdir()):
            directory.rmdir()


def apply(root: Path, changes: list[Change], project: str, display: str, icon: str) -> None:
    # Reserve the checkout before the first edit so two Liftoff runs cannot apply concurrently.
    with (root / MARKER).open("x", encoding="utf-8") as marker:
        apply_changes(root, changes)
        json.dump(
            {"project": project, "display_name": display, "icon": icon},
            marker,
            ensure_ascii=False,
            indent=2,
        )
        marker.write("\n")


def main() -> int:
    print("\n🚀 BURC Launchpad Liftoff", flush=True)
    try:
        project, display = project_values(os.getenv("PROJECT", ""), os.getenv("DISPLAY_NAME", ""))
        icon = project_icon(os.getenv("ICON", ""))
        dry_run = os.getenv("DRY_RUN", "")
        if dry_run not in ("", "0", "1"):
            raise ValueError("Set DRY_RUN=1 to preview changes or DRY_RUN=0 to apply them.")
        root = Path.cwd()
        changes, warnings = plan(root, project, display, icon)
        print(f"[INFO] Project: {project} ({display}) {icon}")
        for change in changes:
            if change.source != change.destination:
                print(f"[INFO] Rename {change.source} -> {change.destination}")
            if change.updated is not None:
                print(f"[INFO] Update {change.destination}")
                for detail in change.details:
                    print(f"       {detail}")
        for warning in warnings:
            print(f"[WARN] {warning}")
        print(f"[INFO] Add {MARKER} with the project identifier, display name, and icon")
        if dry_run == "1":
            print("[SUCCESS] Dry run complete.")
        else:
            apply(root, changes, project, display, icon)
            print("[SUCCESS] Project initialized. Review the changes with git status.")
    except (OSError, ValueError) as error:
        print(f"[FAIL] {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
