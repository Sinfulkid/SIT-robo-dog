from setuptools import setup

package_name = 'go2_TR'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='unitree',
    maintainer_email='unitree@todo.todo',
    description='Unitree Go2 Teach and Repeat node',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'go2_teach_repeat = go2_TR.go2_Teach_Repeat:main',
        ],
    },
)
