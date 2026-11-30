"""Collect PE dependencies and portable configs; never copy the whole conda environment."""
import argparse, json, os, re, shutil
from pathlib import Path
import pefile
import yaml
p=argparse.ArgumentParser(); p.add_argument('--install',type=Path,required=True);p.add_argument('--dependencies',type=Path,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--preserve-config',action='store_true');a=p.parse_args()
source=Path(__file__).resolve().parent.parent/'panthera_cpp'/'robot_cpp'
out=a.output.resolve();out.mkdir(parents=True,exist_ok=True)
search=[a.install/'bin',a.dependencies,a.dependencies.parent.parent]
search+=list(Path('C:/PantheraBuildTools/VC/Redist/MSVC').glob('*/x64/Microsoft.VC*.CRT'))
index={}
for folder in search:
    for f in folder.glob('*.dll'):index.setdefault(f.name.lower(),f)
pending=[a.install/'bin'/'panthera_c_api.dll'];seen=set();manifest={}
while pending:
    f=pending.pop();key=f.name.lower()
    if key in seen:continue
    seen.add(key);shutil.copy2(f,out/f.name);manifest[f.name]=str(f)
    pe=pefile.PE(str(f));imports=[]
    for field in ('DIRECTORY_ENTRY_IMPORT','DIRECTORY_ENTRY_DELAY_IMPORT'):
        imports += [x.dll.decode('ascii').lower() for x in getattr(pe,field,[])]
    pe.close()
    for dep in imports:
        if dep.startswith(('api-ms-','ext-ms-')):continue
        if dep in index:pending.append(index[dep])
        elif not (Path(os.environ['SystemRoot'])/'System32'/dep).exists():raise RuntimeError(f'Missing {dep} required by {f.name}')
(out/'native-files.txt').write_text('\n'.join(sorted(manifest))+'\n', encoding='utf-8')
(out/'native-dependencies.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8')
for role in ('Follower','Leader'):
    config=yaml.safe_load((source/'robot_param'/f'{role}.yaml').read_text(encoding='utf-8'))
    motor=Path(config['robot']['param_file'])
    m=yaml.safe_load((source/'robot_param'/motor).read_text(encoding='utf-8'))
    m['robot']['Serial_Ports']=['COM_CHANGE_ME_'+role.upper()]
    dest=out/'robot_param'/motor;dest.parent.mkdir(parents=True,exist_ok=True)
    if not a.preserve_config or not dest.exists():
        dest.write_text(yaml.safe_dump(m,sort_keys=False,allow_unicode=True),encoding='utf-8')
    config_dest=out/'robot_param'/f'{role}.yaml'
    if not a.preserve_config or not config_dest.exists():
        config_dest.write_text(yaml.safe_dump(config,sort_keys=False,allow_unicode=True),encoding='utf-8')
    urdf=Path(config['urdf']['file_path'])
    target=(out/'robot_param'/urdf).resolve();target.parent.mkdir(parents=True,exist_ok=True)
    shutil.copy2(source/'robot_param'/urdf,target)
shutil.copytree(source/'Panthera-HT_description',out/'Panthera-HT_description',dirs_exist_ok=True)
motor_sample=out/'robot_param'/'single_motor.yaml'
if not a.preserve_config or not motor_sample.exists():
    sample=yaml.safe_load((source.parent/'motor_cpp/robot_param/motor_1.yaml').read_text(encoding='utf-8'))
    sample['robot']['Serial_Ports']=['COM_CHANGE_ME']
    motor_sample.write_text(yaml.safe_dump(sample,sort_keys=False,allow_unicode=True),encoding='utf-8')
names=sorted(f.stem for f in (source/'example').glob('*.cpp') if f.stem!='WindowsExampleRuntime')
program=(Path(__file__).parent/'Panthera.Examples'/'Program.cs').read_text(encoding='utf-8-sig')
assert all('"'+n+'"' in program for n in names), 'Unported C++ example'
assert len(names)>=31
assert all((Path(__file__).parent/'Panthera.Examples'/(n+'.cs')).is_file() for n in names), 'Missing C# example file'
motor_names=sorted('motor_'+f.stem for f in (source/'example'/'motor_example').glob('*.cpp'))
assert all((Path(__file__).parent/'Panthera.Examples'/'motor_example'/(n[6:]+'.cs')).is_file() for n in motor_names)
names+=motor_names
shutil.copy2(source/'include/panthera/third_party/LICENSE.json.MIT',out/'LICENSE.nlohmann-json.MIT')
shutil.copy2(source/'example/trajectory_studio.html',out/'trajectory_studio.html')
for name in names:
    if name.startswith('motor_'):
        (out/(name+'.cmd')).write_text('@echo off\r\n"%~dp0Panthera.Examples.exe" '+name+' %*\r\n',encoding='ascii')
        continue
    (out/(name+'.cmd')).write_text('@echo off\r\n"%~dp0Panthera.Examples.exe" '+name+' --config "%~dp0robot_param\\Follower.yaml" %*\r\n',encoding='ascii')
(out/'self-test.cmd').write_text('@echo off\r\n"%~dp0Panthera.Examples.exe" self-test\r\npause\r\n',encoding='ascii')
(out/'examples.json').write_text(json.dumps(names,indent=2),encoding='utf-8')
print(f'Packaged {len(seen)} native DLLs and {len(names)} examples in {out}')
