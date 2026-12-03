from setuptools import setup

package_name = "mm_arm"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages",
         ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Haobin Zhu",
    maintainer_email="binbinyoulile@users.noreply.github.com",
    description="真机机械臂驱动（UR10 socket 控制 + RG2 URScript + 无硬件自检）",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "arm_node = mm_arm.base_node:main",
            "selftest = mm_arm.selftest:main",
        ],
    },
)
