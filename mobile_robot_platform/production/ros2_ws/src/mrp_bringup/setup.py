from setuptools import setup


PACKAGE = 'mrp_bringup'
setup(
    name=PACKAGE,
    version='0.1.0',
    packages=[PACKAGE],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/mrp_bringup']),
        ('share/mrp_bringup', ['package.xml']),
        ('share/mrp_bringup/launch', ['launch/single_course.launch.py']),
        ('share/mrp_bringup/rviz', ['rviz/single_course.rviz']),
    ],
    entry_points={'console_scripts': ['single_trial = mrp_bringup.trial:main']},
)
