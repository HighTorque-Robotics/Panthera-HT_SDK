import os
import sys
import subprocess
from pathlib import Path
from setuptools import setup, Extension, find_packages
from setuptools.command.build_ext import build_ext

class CMakeExtension(Extension):
    def __init__(self, name, sourcedir=''):
        Extension.__init__(self, name, sources=[])
        self.sourcedir = os.path.abspath(sourcedir)

class CMakeBuild(build_ext):
    def run(self):
        try:
            subprocess.check_output(['cmake', '--version'])
        except OSError:
            raise RuntimeError("CMake必须安装才能构建此项目")

        for ext in self.extensions:
            self.build_extension(ext)

    def build_extension(self, ext):
        extdir = os.path.abspath(os.path.dirname(self.get_ext_fullpath(ext.name)))

        cmake_args = [
            f'-DCMAKE_LIBRARY_OUTPUT_DIRECTORY={extdir}',
            f'-DCMAKE_RUNTIME_OUTPUT_DIRECTORY={extdir}',
            # CMakeLists.txt uses FindPython3, so pass the active Conda Python
            # through the matching variable name.
            f'-DPython3_EXECUTABLE={sys.executable}',
        ]

        # Allow the caller to keep the C++ SDK in the active Conda environment
        # instead of installing it globally under /usr/local.
        cmake_prefix_path = os.environ.get('CMAKE_PREFIX_PATH')
        if cmake_prefix_path:
            cmake_args.append(f'-DCMAKE_PREFIX_PATH={cmake_prefix_path}')
            prefix_paths = [p for p in cmake_prefix_path.split(os.pathsep) if p]
            lib_paths = [os.path.join(p, 'lib') for p in prefix_paths]
            if lib_paths and os.name != 'nt':
                rpath = ';'.join(lib_paths)
                cmake_args += [
                    f'-DCMAKE_BUILD_RPATH={rpath}',
                    f'-DCMAKE_INSTALL_RPATH={rpath}',
                ]

        cfg = 'Debug' if self.debug else 'Release'
        build_args = ['--config', cfg, '--parallel', '4']

        cmake_args += [f'-DCMAKE_BUILD_TYPE={cfg}']
        if os.name == 'nt':
            cmake_args += [
                f'-DCMAKE_LIBRARY_OUTPUT_DIRECTORY_{cfg.upper()}={extdir}',
                f'-DCMAKE_RUNTIME_OUTPUT_DIRECTORY_{cfg.upper()}={extdir}',
            ]

        if not os.path.exists(self.build_temp):
            os.makedirs(self.build_temp)

        subprocess.check_call(['cmake', ext.sourcedir] + cmake_args, cwd=self.build_temp)
        subprocess.check_call(['cmake', '--build', '.'] + build_args, cwd=self.build_temp)

with open("README.md", "r", encoding="utf-8") as fh:
    long_description = fh.read()

setup(
    name="hightorque_robot",
    version="1.0.0",
    author="Tang",
    description="高扭矩机器人电机控制Python接口",
    long_description=long_description,
    long_description_content_type="text/markdown",
    packages=find_packages(),
    ext_modules=[CMakeExtension('hightorque_robot._hightorque_robot')],
    cmdclass=dict(build_ext=CMakeBuild),
    zip_safe=False,
    python_requires='>=3.6',
    install_requires=[
        'numpy>=1.19.0,<2.0',
    ],
    classifiers=[
        "Programming Language :: Python :: 3",
        "Programming Language :: C++",
        "License :: OSI Approved :: MIT License",
        "Operating System :: POSIX :: Linux",
        "Operating System :: Microsoft :: Windows",
    ],
)
