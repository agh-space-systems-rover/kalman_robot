from setuptools import find_packages
from setuptools import setup

setup(
    name='kalman_arm2',
    version='0.0.0',
    packages=find_packages(
        include=('kalman_arm2', 'kalman_arm2.*')),
)
