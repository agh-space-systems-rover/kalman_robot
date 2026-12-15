from setuptools import find_packages
from setuptools import setup

setup(
    name='kalman_master',
    version='0.0.0',
    packages=find_packages(
        include=('kalman_master', 'kalman_master.*')),
)
