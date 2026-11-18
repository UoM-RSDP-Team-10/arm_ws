from glob import glob

from setuptools import setup

package_name = "mycobot_pi_driver"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="student",
    maintainer_email="aburubtito@gmail.com",
    description="myCobot 280 Pi driver (pymycobot) exposing ros2_control-style action interfaces.",
    license="BSD-2-Clause",
    tests_require=["pytest"],
    entry_points={"console_scripts": ["driver_node = mycobot_pi_driver.driver_node:main"]},
)
