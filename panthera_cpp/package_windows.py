"""Collect the native EXEs, their PE dependencies and relocatable robot configs."""
from pathlib import Path
import json
import os
import shutil
import pefile
import yaml

root=Path(__file__).resolve().parents[1]
source=root/'panthera_cpp/robot_cpp/example'
build=root/'build/csharp/native/sdk'
out=root/'dist/cpp/Panthera-Cpp-Windows-x64'
out.mkdir(parents=True,exist_ok=True)
names=sorted(p.stem for p in source.glob('*.cpp') if p.stem!='WindowsExampleRuntime')
names+=sorted('motor_'+p.stem for p in (source/'motor_example').glob('*.cpp'))
assert len(names)==41
pending=[]
for name in names:
    executable=build/(name+'.exe')
    if not executable.is_file():raise FileNotFoundError(executable)
    pending.append(executable)
conda_prefix=Path(os.environ.get('CONDA_PREFIX','C:/panthera-env'))
search=[root/'build/csharp/install/bin',conda_prefix/'Library/bin',conda_prefix]
search+=list(Path('C:/PantheraBuildTools/VC/Redist/MSVC').glob('*/x64/Microsoft.VC*.CRT'))
index={}
for folder in search:
    for f in folder.glob('*.dll'):index.setdefault(f.name.lower(),f)
seen=set()
while pending:
    f=pending.pop()
    if f.name.lower() in seen:continue
    seen.add(f.name.lower())
    shutil.copy2(f,out/f.name)
    pe=pefile.PE(str(f))
    imports=[]
    for field in ('DIRECTORY_ENTRY_IMPORT','DIRECTORY_ENTRY_DELAY_IMPORT'):
        imports.extend(i.dll.decode('ascii').lower() for i in getattr(pe,field,[]))
    pe.close()
    for name in imports:
        if name.startswith(('api-ms-','ext-ms-')):continue
        if name in index:pending.append(index[name])
        elif not (Path(os.environ['SystemRoot'])/'System32'/name).is_file():raise RuntimeError(f'Missing {name} for {f.name}')

config_source=root/'panthera_cpp/robot_cpp/robot_param'
for role in ('Follower','Leader'):
    config=yaml.safe_load((config_source/(role+'.yaml')).read_text(encoding='utf-8'))
    motor_source=(config_source/config['robot']['param_file']).resolve()
    urdf_source=(config_source/config['urdf']['file_path']).resolve()
    config['robot']['param_file']='motor_param/'+motor_source.name
    config['urdf']['file_path']='../Panthera-HT_description/urdf/'+urdf_source.name
    for destination,data in [(out/'robot_param'/f'{role}.yaml',yaml.safe_dump(config,sort_keys=False,allow_unicode=True).encode('utf-8')),
                             (out/'robot_param/motor_param'/motor_source.name,motor_source.read_bytes())]:
        destination.parent.mkdir(parents=True,exist_ok=True)
        if not destination.exists():destination.write_bytes(data)
    (out/'Panthera-HT_description/urdf').mkdir(parents=True,exist_ok=True)
    shutil.copy2(urdf_source,out/'Panthera-HT_description/urdf'/urdf_source.name)
shutil.copytree(source.parent/'Panthera-HT_description',out/'Panthera-HT_description',dirs_exist_ok=True)
single=out/'robot_param/single_motor.yaml'
if not single.exists():
    config=yaml.safe_load((root/'panthera_cpp/motor_cpp/robot_param/motor_1.yaml').read_text(encoding='utf-8'))
    config['robot']['Serial_Ports']=['COM_CHANGE_ME']
    single.write_text(yaml.safe_dump(config,sort_keys=False,allow_unicode=True),encoding='utf-8')
shutil.copy2(source/'trajectory_studio.html',out/'trajectory_studio.html')
shutil.copy2(root/'panthera_cpp/README.md',out/'README.md')
shutil.copy2(source.parent/'include/panthera/third_party/LICENSE.json.MIT',out/'LICENSE.nlohmann-json.MIT')
(out/'trajectory').mkdir(exist_ok=True)
(out/'examples.json').write_text(json.dumps(names,indent=2),encoding='utf-8')
(out/'使用说明.txt').write_text('''Panthera C++ Windows x64 可执行程序

直接双击 0_robot_get_state.exe 读取机械臂状态。
双击其他同名 exe 运行相应例程，运动/标定程序会先弹窗确认。
不需要 PowerShell、conda、Python 或 .NET。
按 Ctrl+C 停止；程序正常结束后按 Enter 关闭窗口。

完整 Windows 安装、编译和启动教程见本目录 README.md。
本机配置来自 C++ SDK，当前从臂串口见：
robot_param/motor_param/6dof_Panthera_params_follower.yaml 的 Serial_Ports。
换电脑时修改为实际 COM 口。单电机示例还需配置 single_motor.yaml 的电机型号、ID 和串口。

5_replay_trajectory.exe 双击后选择 JSONL 文件。
5_trajectory_gui.exe 双击后打开本机浏览器界面；关闭网页不会结束后台进程，
请使用页面上的停止全部按钮并在终端按 Ctrl+C 退出。
5_teleop_control.exe 使用 Leader.yaml 和 Follower.yaml，必须配置不同的串口。

复制时请复制整个目录，不要只拿走一个 exe。DLL 和 Panthera-HT_description、robot_param 都是运行所需文件。
发布目录的 YAML 可自行修改，重新打包不会覆盖已有配置。
''',encoding='utf-8-sig')
print(f'Packaged {len(names)} executables, {len(seen)-len(names)} DLLs: {out}')
