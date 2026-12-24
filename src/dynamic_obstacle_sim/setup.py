from setuptools import setup
from catkin_pkg.python_setup import generate_distutils_setup

setup(**generate_distutils_setup(packages=['dynamic_obstacle_sim'], package_dir={'': 'src'}))
