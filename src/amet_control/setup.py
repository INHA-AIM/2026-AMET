from setuptools import find_packages, setup

package_name = "amet_control"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="AMET Team",
    maintainer_email="team@example.com",
    description="Single safe gateway to the official vehicle command topic.",
    license="Proprietary",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": ["control_node = amet_control.control_node:main"],
    },
)
