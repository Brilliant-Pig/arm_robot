from setuptools import setup

package_name = 'arm_vision'

setup(
    name=package_name,
    version='0.0.0',

    packages=[package_name],

    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),

        ('share/' + package_name,
         ['package.xml']),
    ],

    install_requires=[
        'setuptools',
    ],

    zip_safe=True,

    maintainer='orangepi',
    maintainer_email='orangepi@todo.todo',

    description='arm vision package',

    license='Apache-2.0',

    entry_points={
        'console_scripts': [
            'capture_checkerboard = arm_vision.capture_checkerboard:main',
            'calibrate_camera = arm_vision.calibrate_camera:main',
            'undistort_live = arm_vision.undistort_live:main',
            'homography_calibration = arm_vision.homography_calibration:main',
            'board_calibrate = arm_vision.board_calibrate:main',
            'publish_camera_tf = arm_vision.publish_tf:main',
            'pixel_to_base = arm_vision.pixel_to_base:main',
        ],
    },
)