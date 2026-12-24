#!/usr/bin/env python3
"""Linux process counters for actual ROS node PIDs, stopped with SIGINT."""
import argparse,json,os,signal,socket,time,xmlrpc.client
from pathlib import Path
import rosgraph

def main():
    socket.setdefaulttimeout(2.)
    parser=argparse.ArgumentParser();parser.add_argument('--output',type=Path,required=True);args=parser.parse_args()
    running=[True]
    signal.signal(signal.SIGINT,lambda *_:running.__setitem__(0,False))
    master=rosgraph.Master('/phase0204_monitor');known=set()
    names=['/ego_shadow/collision_map','/ego_shadow/planner','/ego_shadow/dynamic_candidate_refiner','/visual_depth_tracker','/depth_detector']
    with args.output.open('w') as stream:
        while running[0]:
            for name in names:
                try:
                    uri=master.lookupNode(name)
                    code,_,pid=xmlrpc.client.ServerProxy(uri).getPid('/phase0204_monitor')
                    if code!=1:continue
                    proc=Path('/proc')/str(pid);fields=(proc/'stat').read_text().rsplit(')',1)[1].split()
                    row=dict(monotonic=time.monotonic(),node=name,pid=pid,cpu_seconds=(int(fields[11])+int(fields[12]))/os.sysconf('SC_CLK_TCK'),
                        rss_bytes=int(fields[21])*os.sysconf('SC_PAGE_SIZE'),threads=int(fields[17]))
                    if pid not in known:
                        known.add(pid);row['command']=(proc/'cmdline').read_bytes().decode(errors='replace').split('\0')
                        env=(proc/'environ').read_bytes().decode(errors='replace').split('\0')
                        row['thread_environment']=[v for v in env if v.startswith(('OPENBLAS_NUM_THREADS=','OMP_NUM_THREADS=','MKL_NUM_THREADS='))]
                    stream.write(json.dumps(row)+'\n');stream.flush()
                except Exception as error:
                    stream.write(json.dumps(dict(monotonic=time.monotonic(),node=name,error=str(error)))+'\n')
            time.sleep(1.)
if __name__=='__main__':main()
