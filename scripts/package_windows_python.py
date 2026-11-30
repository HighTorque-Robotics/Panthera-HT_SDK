"""Build the high-level wheel and a Windows installer ZIP from repaired native wheels.

Run with the maintainer environment (Python 3.10 with wheel and PyYAML).
No robot connection is opened. Existing releases are never removed.
"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tarfile
import tempfile
import zipfile

import yaml

ROOT = Path(__file__).resolve().parents[1]
VERSION = '1.0.0'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--native-wheel', type=Path, default=ROOT / 'panthera_python/motor_whl/hightorque_robot-1.0.0-cp310-cp310-win_amd64.whl')
    parser.add_argument('--micromamba-archive', type=Path, required=True)
    parser.add_argument('--output', type=Path, default=ROOT / 'dist/windows-python')
    args = parser.parse_args()
    output = args.output.resolve()
    if output.exists():
        raise FileExistsError(f'Use a new output directory: {output}')
    with zipfile.ZipFile(args.native_wheel) as wheel:
        if not any(n.endswith('.dll') for n in wheel.namelist()):
            raise ValueError('Use a delvewheel-repaired native wheel with bundled DLLs.')
    output.mkdir(parents=True)
    kit = output / f'Panthera-Python-Windows-x64-{VERSION}'
    kit.mkdir()
    wheels = kit / 'wheels'
    wheels.mkdir()
    shutil.copy2(args.native_wheel, wheels)
    template = ROOT / 'packaging/windows-python'
    for source in template.iterdir():
        if source.is_file():
            # BOM lets Windows PowerShell 5.1 correctly decode non-ASCII paths/text.
            encoding = 'utf-8-sig' if source.suffix == '.ps1' else 'utf-8'
            (kit / source.name).write_text(source.read_text(encoding='utf-8'), encoding=encoding)
    (kit / 'licenses').mkdir()
    shutil.copy2(ROOT / 'LICENSE', kit / 'licenses/Panthera-LICENSE.txt')
    for vendor in ('lcm', 'serial_cmake'):
        for source in (ROOT / 'panthera_cpp/motor_cpp/third_part' / vendor).glob('*'):
            if source.is_file() and source.name.upper().startswith(('LICENSE', 'COPYING')):
                shutil.copy2(source, kit / 'licenses' / f'{vendor}-{source.name}')
    # Extract only the selected executable and license text, never arbitrary tar paths.
    with tarfile.open(args.micromamba_archive) as archive:
        for member in archive.getmembers():
            if not member.isfile():
                continue
            if member.name == 'Library/bin/micromamba.exe':
                target = kit / 'tools/micromamba.exe'
            elif member.name.startswith('info/licenses/'):
                relative = Path(member.name).relative_to('info/licenses')
                if '..' in relative.parts:
                    raise ValueError('Invalid license path')
                target = kit / 'licenses/micromamba' / relative
            else:
                continue
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_bytes(archive.extractfile(member).read())
    if not (kit / 'tools/micromamba.exe').is_file() or not (kit / 'licenses/micromamba').is_dir():
        raise ValueError('Micromamba executable/licenses missing from archive')

    with tempfile.TemporaryDirectory(prefix='panthera-wheel-') as temporary:
        stage = Path(temporary)
        package = stage / 'Panthera_lib'
        shutil.copytree(ROOT / 'panthera_python/scripts/Panthera_lib', package,
                        ignore=shutil.ignore_patterns('__pycache__', '*.pyc'))
        resources = package / '_resources'
        shutil.copytree(ROOT / 'panthera_python/robot_param', resources / 'robot_param')
        model = 'Panthera-HT_description_V1.1.0'
        shutil.copytree(ROOT / 'panthera_python' / model / 'urdf', resources / model / 'urdf')
        for path in resources.rglob('*.yaml'):
            content = yaml.safe_load(path.read_text(encoding='utf-8-sig'))
            if 'Serial_Type' in content.get('robot', {}):
                content['robot']['Serial_Type'] = 'COM'
                content['robot']['Serial_Ports'] = []
                path.write_text(yaml.safe_dump(content, allow_unicode=True, sort_keys=False), encoding='utf-8')
        data = [p.relative_to(package).as_posix() for p in resources.rglob('*') if p.is_file()]
        (stage / 'LICENSE').write_bytes((ROOT / 'LICENSE').read_bytes())
        setup = dict(name='panthera-ht', version=VERSION, packages=['Panthera_lib'],
                     description='Panthera high-level robot SDK and configuration tools',
                     python_requires='>=3.10,<3.11', license='MIT',
                     package_data={'Panthera_lib': data},
                     install_requires=['hightorque-robot==1.0.0', 'numpy>=1.26,<2',
                                       'PyYAML>=6,<7', 'scipy>=1.9,<1.16', 'osqp==1.1.3'],
                     entry_points={'console_scripts': ['panthera=Panthera_lib.__main__:main']})
        (stage / 'setup.py').write_text('from setuptools import setup\nsetup(**' + repr(setup) + ')\n', encoding='utf-8')
        subprocess.run([sys.executable, 'setup.py', 'bdist_wheel', '--dist-dir', str(wheels)], cwd=stage, check=True)

    # Bundle only pip dependencies; NumPy/SciPy/PyYAML/Pinocchio are supplied by Conda.
    subprocess.run([sys.executable, '-m', 'pip', 'download', '--only-binary=:all:',
                    '--no-deps', '--dest', str(wheels), '--platform', 'win_amd64',
                    '--python-version', '310', '--implementation', 'cp', '--abi', 'cp310',
                    'osqp==1.1.3', 'jinja2==3.1.6', 'MarkupSafe==3.0.3',
                    'joblib==1.5.2', 'cloudpickle==3.1.2'], check=True)
    examples = kit / 'examples'
    examples.mkdir()
    for source in (ROOT / 'panthera_python/scripts').glob('*.py'):
        shutil.copy2(source, examples)
    # Example auxiliary modules/assets are preserved; no recording/output caches.
    for name in ('Quest_controller_stream', 'motor_example'):
        shutil.copytree(ROOT / 'panthera_python/scripts' / name, examples / name,
                        ignore=shutil.ignore_patterns('__pycache__', '*.pyc'))
    for name, action in [('01_install', None), ('02_configure', 'configure'),
                         ('03_read_state', 'state'), ('04_terminal', 'terminal'), ('05_check', 'doctor')]:
        if action is None:
            command = 'powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0install.ps1"'
        else:
            keep_open = '-NoExit ' if action == 'terminal' else ''
            command = f'powershell.exe -NoProfile {keep_open}-ExecutionPolicy Bypass -File "%~dp0run-sdk.ps1" -Action {action}'
        (kit / f'{name}.cmd').write_text('@echo off\r\n' + command + '\r\npause\r\n', encoding='ascii')
    checksums = [dict(path=p.relative_to(kit).as_posix(), sha256=hashlib.sha256(p.read_bytes()).hexdigest())
                 for p in sorted(kit.rglob('*')) if p.is_file()]
    (kit / 'SHA256SUMS.json').write_text(json.dumps(checksums, indent=2), encoding='utf-8')
    archive = shutil.make_archive(str(kit), 'zip', output, kit.name)
    digest = hashlib.sha256(Path(archive).read_bytes()).hexdigest()
    (output / 'SHA256SUMS.txt').write_text(f'{digest}  {Path(archive).name}\n', encoding='ascii')
    print(f'RELEASE: {archive}')


if __name__ == '__main__':
    main()
