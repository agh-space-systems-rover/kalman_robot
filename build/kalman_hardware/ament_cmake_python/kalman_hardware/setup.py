from setuptools import find_packages
from setuptools import setup

setup(
    name='kalman_hardware',
    version='0.0.0',
    packages=find_packages(
        include=('kalman_hardware', 'kalman_hardware.*')),
)
