from setuptools import setup

package_name = 'limo_waypoint_nav'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name, ['package.xml', 'points.yaml']),
        ('share/' + package_name, ['package.xml', 'points_mission1.yaml']),
        ('share/' + package_name, ['package.xml', 'points_mission2.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='agilex',
    maintainer_email='you@example.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'waypoint_nav = limo_waypoint_nav.limo_waypoint_nav:main'
        ],
    },
)
