from setuptools import find_packages, setup

PACKAGE_NAME = "arctos_application"

setup(
    name=PACKAGE_NAME,
    version="0.1.0",
    packages=find_packages(exclude=["test", "test.*"]),
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            [f"resource/{PACKAGE_NAME}"],
        ),
        (
            f"share/{PACKAGE_NAME}",
            ["package.xml"],
        ),
    ],
    install_requires=["setuptools"],
    zip_safe=False,
    maintainer="Boston University Robotics Club",
    maintainer_email="burobotclub@gmail.com",
    description="ARCTOS Python CAN tooling",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "virtual_can_broker = arctos_application.emulators.can_broker:main",
            "mks_motor_emulator = arctos_application.emulators.mks_bus:main",
        ],
    },
)
