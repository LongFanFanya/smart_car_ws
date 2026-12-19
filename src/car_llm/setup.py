from setuptools import setup

package_name = "car_llm"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="longrunfan",
    maintainer_email="2416996062@qq.com",
    description="本地 Ollama 指令解析并分发到小车导航/视觉跟随功能",
    license="TODO",
    entry_points={
        "console_scripts": [
            "llm_parse = car_llm.cli:main",
            "llm_node = car_llm.node:main",
        ],
    },
)
