from setuptools import find_packages
from setuptools import setup

setup(
    name='kalman_arm_utils',
    version='1.0.0',
    packages=find_packages(
        include=('kalman_arm_utils', 'kalman_arm_utils.*')),
)
