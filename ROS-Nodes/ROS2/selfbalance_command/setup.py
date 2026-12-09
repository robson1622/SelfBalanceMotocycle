from setuptools import setup

package_name = 'selfbalance_command'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Robson Borges dos Santos',
    maintainer_email='user@example.com',
    description='No de comando (computador) da Self Balance Motorcycle',
    license='MIT',
    entry_points={
        'console_scripts': [
            'command_node = selfbalance_command.command_node:main',
            'joystick_node = selfbalance_command.joystick_node:main',
        ],
    },
)
