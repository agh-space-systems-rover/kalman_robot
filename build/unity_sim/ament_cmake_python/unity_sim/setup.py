from setuptools import find_packages
from setuptools import setup

setup(
    name='unity_sim',
    version='0.0.0',
    packages=find_packages(
        include=('unity_sim', 'unity_sim.*')),
)
