from setuptools import find_packages
from setuptools import setup

setup(
    name='yolo_ros',
    version='0.0.0',
    packages=find_packages(
        include=('yolo_ros', 'yolo_ros.*')),
)
