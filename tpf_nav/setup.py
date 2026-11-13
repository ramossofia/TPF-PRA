from glob import glob
import os
from setuptools import find_packages, setup

package_name = "tpf_nav"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        (os.path.join("share", package_name, "rviz"), glob("rviz/*.rviz")),
        (os.path.join("share", package_name, "docs"), glob("docs/*.md")),
    ],
    install_requires=["setuptools", "numpy"],
    zip_safe=True,
    maintainer="Equipo TPF-PRA",
    maintainer_email="",
    description="TP Final PRA - Parte B: localizacion y navegacion autonoma",
    license="Apache-2.0",
    entry_points={"console_scripts": [
        "nav = tpf_nav.nav_node:main",
        "registrar_evaluacion = tpf_nav.tools.registrar_evaluacion:main",
        "analizar_evaluacion = tpf_nav.tools.analizar_evaluacion:main",
    ]},
)
