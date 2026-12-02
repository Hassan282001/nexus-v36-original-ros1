# ! DO NOT MANUALLY INVOKE THIS setup.py, USE CATKIN INSTEAD

from distutils.core import setup
from catkin_pkg.python_setup import generate_distutils_setup

# fetch values from package.xml
setup_args = generate_distutils_setup(
    packages=['nexus_controllers'],
    package_dir={'': 'node'},
    requires=['std_msgs', 'rospy', 'nexus_action_service_definitions']

)

setup(**setup_args)
