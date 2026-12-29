from setuptools import setup

package_name = 'arm_control'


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

    description='arm control package',

    license='Apache-2.0',


    entry_points={

        'console_scripts':[

            'ik_node = arm_control.ik_node:main',

        ],

    },
)