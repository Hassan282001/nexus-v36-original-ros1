from distutils.core import setup
from catkin_pkg.python_setup import generate_distutils_setup

# fetch values from package.xml
setup_args = generate_distutils_setup(
    packages=['nexus_radius_calibration'],  
    package_dir={'': 'src'},  # if your package is in the 'src' directory
)

setup(**setup_args)
