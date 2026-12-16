from setuptools import find_packages, setup

package_name = 'gvido_gui'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/qml', ['qml_preview/Main.qml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='gvido-boss',
    maintainer_email='gvido-boss@todo.todo',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'zlac_plc_panel = gvido_gui.zlac_plc_panel:main',
            'zlac_plc_panel_tk = gvido_gui.zlac_plc_panel_tk:main',
        ],
    },
)
