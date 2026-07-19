from setuptools import find_packages, setup

package_name = 'localisation'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Prajeeth',
    maintainer_email='prajeeth.gunasekaran@hs-coburg.de',
    description='Localization module node for the SwachhBot project.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            # Fixed: Points to your actual localization node executable now
            'localisation_node = localisation.localisation_node:main',
        ],
    },
)