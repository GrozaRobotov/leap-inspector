import os
from glob import glob

from setuptools import setup

package_name = "leap_inspector"

model_dirs = [
    "leap_tower",
    "leap_insulator_black",
    "leap_insulator_brown",
    "leap_insulator_red",
]

data_files = [
    ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
    ("share/" + package_name, ["package.xml"]),
    ("share/" + package_name + "/launch", glob("launch/*.py")),
    ("share/" + package_name + "/config", glob("config/*.yaml")),
    ("share/" + package_name + "/web", glob("web/*")),
]

for model_dir in model_dirs:
    data_files.append(
        (
            f"share/{package_name}/models/{model_dir}",
            glob(f"models/{model_dir}/*"),
        )
    )

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=data_files,
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="NTO LEP Inspector team",
    maintainer_email="team@example.com",
    description="Обследование макета ЛЭП квадрокоптером Клевер 5",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "mission = leap_inspector.mission_node:main",
            "web = leap_inspector.web_server:main",
            "generate_world = leap_inspector.generate_world:main",
            "check_results = leap_inspector.check_results:main",
        ],
    },
)
