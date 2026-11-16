#!/usr/bin/env python3
"""Package source, pinned references and evidence; exclude all build products."""
import argparse
import hashlib
import json
from pathlib import Path
import zipfile

ROOT=Path(__file__).resolve().parents[1]


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=ROOT/'MDP-KERAN-handoff.zip')
    args=parser.parse_args();args.output.parent.mkdir(parents=True,exist_ok=True)
    files=[]
    for name in ('src','scripts','offline','maps','references','evidence'):
        for path in (ROOT/name).rglob('*'):
            if (path.is_file() and not path.is_symlink() and path.suffix not in ('.pyc','.pyo')
                    and not any(p in ('__pycache__','.pytest_cache','.git') for p in path.relative_to(ROOT).parts)):
                files.append(path)
    files.extend(p for p in ROOT.iterdir() if p.is_file() and
                 (p.suffix=='.md' or p.name in ('requirements.txt','.gitignore')))
    files=sorted(set(files))
    checks={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
    manifest=dict(schema_version=1,source='Top-level src; no nested old handoff or local_integration',
                  github_uploaded=False,sha256=checks)
    with zipfile.ZipFile(args.output,'w',zipfile.ZIP_DEFLATED) as archive:
        for path in files:archive.write(path,'MDP-KERAN-handoff/'+str(path.relative_to(ROOT)))
        archive.writestr('MDP-KERAN-handoff/HANDOFF_MANIFEST.json',json.dumps(manifest,indent=2)+'\n')
    with zipfile.ZipFile(args.output) as archive:
        assert archive.testzip() is None
        for name,checksum in checks.items():
            assert hashlib.sha256(archive.read('MDP-KERAN-handoff/'+name)).hexdigest()==checksum
    print(json.dumps(dict(file=str(args.output),payload_files=len(files),
                         sha256=hashlib.sha256(args.output.read_bytes()).hexdigest()),indent=2))


if __name__=='__main__':main()
