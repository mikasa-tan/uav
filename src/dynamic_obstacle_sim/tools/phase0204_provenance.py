#!/usr/bin/env python3
"""Capture actual source files (including untracked files), inputs and environment."""
import argparse,hashlib,json,os,platform,subprocess,sys,zipfile
from pathlib import Path

def sha(path):
    digest=hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda:stream.read(1024*1024),b''):digest.update(chunk)
    return digest.hexdigest()

def capture(repo,out,inputs):
    out.mkdir(parents=True,exist_ok=False)
    extensions={'.py','.cpp','.h','.hpp','.msg','.srv','.launch','.yaml','.xml','.bash','.sh','.cfg','.md'}
    manifest={}
    with zipfile.ZipFile(out/'source.zip','w',compression=zipfile.ZIP_DEFLATED) as archive:
        for path in sorted((repo/'src').rglob('*')):
            if not path.is_file() or '__pycache__' in path.parts:continue
            if path.suffix not in extensions and path.name not in ('CMakeLists.txt','package.xml'):continue
            name=path.relative_to(repo).as_posix();manifest[name]=sha(path);archive.write(path,name)
    (out/'source_manifest.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8')
    bags=sorted(inputs.glob('scene*.bag'))
    if not bags:raise ValueError('No finalized input scene*.bag')
    (out/'input_bags.json').write_text(json.dumps([dict(path=str(p.resolve()),bytes=p.stat().st_size,sha256=sha(p)) for p in bags],indent=2),encoding='utf-8')
    environment=dict(python=sys.version,executable=sys.executable,platform=platform.platform(),
        thread_environment={k:os.environ.get(k) for k in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS')})
    for name in ('numpy','scipy','osqp','threadpoolctl'):
        try:
            module=__import__(name);environment[name]=getattr(module,'__version__','unknown')
            if name=='threadpoolctl':environment['threadpools']=module.threadpool_info()
        except ImportError:environment[name]='unavailable'
    (out/'environment.json').write_text(json.dumps(environment,indent=2),encoding='utf-8')
    commands={'commit.txt':['git','rev-parse','HEAD'],'git_status.txt':['git','status','--short'],
              'source_diff.patch':['git','diff','--binary','HEAD'],'cpu.txt':['lscpu'],
              'memory.txt':['free','-b'],'ros_version.txt':['rosversion','roslaunch']}
    for name,command in commands.items():
        try:result=subprocess.run(command,cwd=repo,stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
        except OSError as error:(out/name).write_text(str(error));continue
        (out/name).write_bytes(result.stdout)
    binaries={}
    for rel in ('devel/lib/plan_env/collision_map_node','devel/lib/ego_planner/ego_planner_node','devel/lib/onboard_detector/depth_detector_node','devel/lib/libplan_env.so'):
        path=repo/rel
        if path.is_file():binaries[rel]=sha(path)
    (out/'binary_sha256.json').write_text(json.dumps(binaries,indent=2))

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--repo',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True);parser.add_argument('--inputs',type=Path,required=True)
    args=parser.parse_args();capture(args.repo.resolve(),args.output,args.inputs)
