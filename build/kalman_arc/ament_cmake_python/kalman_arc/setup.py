from setuptools import find_packages
from setuptools import setup

setup(
    name='kalman_arc',
    version='0.0.0',
    packages=find_packages(
        include=('kalman_arc', 'kalman_arc.*')),
)
