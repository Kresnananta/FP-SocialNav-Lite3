from distutils.core import setup
from catkin_pkg.python_setup import generate_distutils_setup

d = generate_distutils_setup(
    packages=["lite3_social_nav"],
    package_dir={"": "src"},
)
setup(**d)
