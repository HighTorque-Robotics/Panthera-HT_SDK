"""Create a shareable archive without changing the local runtime's COM configuration."""
import argparse
from pathlib import Path
import zipfile
import yaml

p=argparse.ArgumentParser()
p.add_argument('directory',type=Path)
args=p.parse_args()
source=args.directory.resolve()
target=source.with_suffix('.zip')
temporary=target.with_suffix('.zip.tmp')
with zipfile.ZipFile(temporary,'w',zipfile.ZIP_DEFLATED,compresslevel=6) as archive:
    for file in sorted(source.rglob('*')):
        if not file.is_file():
            continue
        relative=file.relative_to(source)
        data=file.read_bytes()
        if file.suffix=='.yaml':
            config=yaml.safe_load(data)
            robot=config.get('robot',{}) if isinstance(config,dict) else {}
            if 'Serial_Ports' in robot:
                robot['Serial_Ports']=['COM_CHANGE_ME']
                data=yaml.safe_dump(config,sort_keys=False,allow_unicode=True).encode('utf-8')
        archive.writestr(str(Path(source.name)/relative).replace('\\','/'),data)
temporary.replace(target)
print(target)
