from setuptools import setup

package_name = 'arm_hardware'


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
        'setuptools'
    ],

    zip_safe=True,

    entry_points={
        'console_scripts': [

            'servo_driver = arm_hardware.servo_driver_node:main',
            'vision_grasp_node = arm_hardware.vision_grasp_node:main',

        ],
    },
)