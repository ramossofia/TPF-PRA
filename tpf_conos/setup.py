from glob import glob
import os
from setuptools import find_packages, setup

package_name = "tpf_conos"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        (os.path.join("share", package_name, "escenarios"), glob("escenarios/*.yaml")),
        (os.path.join("share", package_name, "maps"), glob("maps/*")),
        (os.path.join("share", package_name, "rviz"), glob("rviz/*.rviz")),
        (os.path.join("share", package_name, "docs"), glob("docs/*.md")),
    ],
    install_requires=["setuptools", "numpy", "pyyaml"],
    zip_safe=True,
    maintainer="Equipo TPF-PRA",
    maintainer_email="",
    description="TP Final PRA - Parte C: busqueda de conos rojos",
    license="Apache-2.0",
    entry_points={"console_scripts": [
        "detector = tpf_conos.detector_node:main",
        "detector_falso = tpf_conos.detector_falso:main",
        "mision = tpf_conos.mision_node:main",
        "spawn_escenario = tpf_conos.tools.spawn_escenario:main",
        "ajustar_hsv = tpf_conos.tools.ajustar_hsv:main",
        "extraer_imagenes = tpf_conos.tools.extraer_imagenes:main",
    ]},
)
