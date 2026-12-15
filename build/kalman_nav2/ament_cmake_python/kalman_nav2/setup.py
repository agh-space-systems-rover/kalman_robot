from setuptools import find_packages
from setuptools import setup

setup(
    name='kalman_nav2',
    version='0.0.0',
    packages=find_packages(
        include=('kalman_nav2', 'kalman_nav2.*')),
)
