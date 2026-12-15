from setuptools import find_packages
from setuptools import setup

setup(
    name='kalman_supervisor',
    version='0.0.0',
    packages=find_packages(
        include=('kalman_supervisor', 'kalman_supervisor.*')),
)
