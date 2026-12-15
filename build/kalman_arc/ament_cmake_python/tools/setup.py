from setuptools import find_packages
from setuptools import setup

setup(
    name='tools',
    version='0.0.0',
    packages=find_packages(
        include=('tools', 'tools.*')),
)
