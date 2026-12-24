#!/usr/bin/env python3
"""Read PX4 versions/parameters and collect only the position-controller source for review."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess


def run(argv):
    p=subprocess.run(argv,capture_output=True,text=True,timeout=15)
    return dict(returncode=p.returncode,stdout=p.stdout.strip(),stderr=p.stderr.strip())


def main():
    import rospy
    from mavros_msgs.srv import ParamGet
    ap=argparse.ArgumentParser();ap.add_argument('--out',required=True);ap.add_argument('--px4-dir')
    a=ap.parse_args(rospy.myargv()[1:]);out=Path(a.out);out.mkdir(parents=True,exist_ok=True)
    rospy.init_node('collect_planner_runtime_context',anonymous=True)
    report=dict(firmware_modified=False,parameters={},source_files=[])
    report['mavros_version']=run(['rosversion','mavros'])
    found=run(['rospack','find','px4']);report['px4_package']=found
    path=a.px4_dir or (found['stdout'] if found['returncode']==0 else None)
    if path:
        root=Path(path).resolve();report['px4_path']=str(root)
        report['px4_version']=run(['git','-C',str(root),'describe','--tags','--always','--dirty'])
        report['px4_commit']=run(['git','-C',str(root),'rev-parse','HEAD'])
        for directory in ('src/modules/mc_pos_control','src/modules/mc_pos_control/PositionControl'):
            for p in sorted((root/directory).glob('*')):
                if p.is_file() and p.suffix in ('.cpp','.hpp','.h','.c'):
                    relative=p.relative_to(root);target=out/'px4_controller_source'/relative
                    target.parent.mkdir(parents=True,exist_ok=True);shutil.copyfile(p,target)
                    report['source_files'].append(dict(path=str(relative),sha256=hashlib.sha256(p.read_bytes()).hexdigest()))
    try:
        rospy.wait_for_service('/mavros/param/get',timeout=5)
        get=rospy.ServiceProxy('/mavros/param/get',ParamGet)
        for name in ('MPC_XY_VEL_MAX','MPC_Z_VEL_MAX_UP','MPC_Z_VEL_MAX_DN','MPC_ACC_HOR_MAX','MPC_ACC_UP_MAX',
                     'MPC_ACC_DOWN_MAX','MPC_TILTMAX_AIR','COM_OF_LOSS_T','COM_OBL_RC_ACT','COM_OBL_ACT'):
            value=get(param_id=name);report['parameters'][name]=dict(success=value.success,integer=value.value.integer,real=value.value.real)
    except Exception as exc:report['parameter_read_error']=str(exc)
    (out/'px4_runtime_context.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
    print('Runtime context saved; no firmware or controller parameters changed.')


if __name__=='__main__':main()
