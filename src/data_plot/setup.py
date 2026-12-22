"""
@file setup.py
@brief data_plot 包的构建配置

使用 setuptools 构建 ROS 2 ament_python 类型的 Python 包，
并注册 data_plot 可执行入口（控制台脚本）。
"""

from setuptools import find_packages, setup

# 包名称（须与 package.xml 中的 <name> 一致）
package_name = 'data_plot'

setup(
    name=package_name,
    version='0.0.0',
    # 自动查找包（排除 test 目录）
    packages=find_packages(exclude=['test']),
    # 安装额外数据文件：
    # 1. ament 资源索引文件（标记该包为 ament 包）
    # 2. package.xml（包清单）
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    # 包维护者信息（占位，可后续补充）
    maintainer='codspielen',
    maintainer_email='codspielen@git.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    # 注册控制台脚本入口：
    # 运行 `ros2 run data_plot data_plot` 时执行 data_plot.data_plot 模块的 main 函数
    entry_points={
        'console_scripts': [
            'data_plot = data_plot.data_plot:main'
        ],
    },
)
