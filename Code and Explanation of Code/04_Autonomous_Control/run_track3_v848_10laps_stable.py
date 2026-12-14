#!/usr/bin/env python3
"""Record selected ROS2 topics and run the V848 endurance mode in Unity."""
import os, sys, time, signal, subprocess, threading, re, sqlite3, shutil, json
from pathlib import Path
from datetime import datetime

PREFIX='/autodrive/f1tenth_1/'
CORE=['/tf','/tf_static','/map']+[PREFIX+s for s in ('lidar','left_encoder','right_encoder','steering','throttle')]
COPIES=['/track3/endurance/events','/track3/endurance/command_copy']

def stop(proc):
    if proc is None or proc.poll() is not None: return
    os.killpg(proc.pid,signal.SIGINT)
    try: proc.wait(timeout=15)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid,signal.SIGTERM)
        try: proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid,signal.SIGKILL); proc.wait()

def main():
    root=Path.home()/'autodrive_ws'
    if os.environ.get('ROS_DOMAIN_ID')!='10' or os.environ.get('ROS_LOCALHOST_ONLY')!='1':
        raise RuntimeError('Source ROS environment and set domain 10 / localhost only')
    if not shutil.which('ros2'): raise RuntimeError('ROS2 CLI not found')
    nodes=subprocess.check_output(['ros2','node','list'],text=True,timeout=15)
    if 'rosbag2_recorder' in nodes or 'track3_controller_v6' in nodes or 'track3_controller_v2' in nodes:
        raise RuntimeError('Stop old controller and recorder before running endurance')
    listing=subprocess.check_output(['ros2','topic','list','-t'],text=True,timeout=15)
    types={m.group(1):m.group(2) for m in re.finditer(r'^(\/\S+)\s+\[(.*?)\]',listing,re.M)}
    missing=set(CORE)-types.keys()
    if missing: raise RuntimeError('Missing ROS topics: '+', '.join(sorted(missing)))
    paths=sorted(t for t,v in types.items() if 'nav_msgs/msg/Path' in v)
    if not paths: raise RuntimeError('No nav_msgs/Path topic: check Terminal 7')
    extra=sorted(t for t,v in types.items() if t in ('/clock','/rosout') or (t.startswith(PREFIX) and any(k in v for k in ('sensor_msgs/msg/Imu','nav_msgs/msg/Odometry','geometry_msgs/msg/PoseStamped','geometry_msgs/msg/TwistStamped'))))
    topics=list(dict.fromkeys(CORE+paths+extra+COPIES))
    run=root/'endurance_runs'/datetime.now().strftime('v848_10laps_stable_%Y%m%d_%H%M%S_%f')
    run.mkdir(parents=True,exist_ok=False)
    (run/'topics.txt').write_text(listing+'\nRECORDED:\n'+'\n'.join(topics)+'\n')
    (run/'qos.yaml').write_text('/map:\n  reliability: reliable\n  durability: transient_local\n  history: keep_last\n  depth: 1\n/tf_static:\n  reliability: reliable\n  durability: transient_local\n  history: keep_last\n  depth: 100\n')
    env=dict(os.environ,TRACK3_ENDURANCE_RUN=str(run))
    print('OUTPUT:',run,flush=True)
    bag=controller=None; thread=None; rc=1; interrupted=False
    with (run/'rosbag_record.log').open('w') as baglog, (run/'controller.log').open('w') as log:
        try:
            bag=subprocess.Popen(['ros2','bag','record','-s','sqlite3','-o',str(run/'rosbag'),'--qos-profile-overrides-path',str(run/'qos.yaml'),*topics],stdout=baglog,stderr=subprocess.STDOUT,start_new_session=True,stdin=subprocess.DEVNULL)
            deadline=time.monotonic()+25
            # Confirm live sensors and path discovery before authorizing any motion.
            while time.monotonic()<deadline and bag.poll() is None:
                data=(run/'rosbag_record.log').read_text(errors='replace')
                if all("Subscribed to topic '"+t+"'" in data for t in CORE+paths): break
                time.sleep(.2)
            else: raise RuntimeError('Rosbag readiness failed; inspect rosbag_record.log')
            print('ROSBAG READY | Live sensors, TF, map and path subscribed',flush=True)
            controller=subprocess.Popen([sys.executable,'-u',str(root/'scripts/track3_integrated_controller_v848_10laps_stable.py')],stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,bufsize=1,env=env,start_new_session=True,stdin=subprocess.DEVNULL)
            def drain():
                for line in controller.stdout:
                    log.write(line); log.flush(); print(line,end='',flush=True)
            thread=threading.Thread(target=drain,daemon=True); thread.start()
            while controller.poll() is None:
                if bag.poll() is not None:
                    raise RuntimeError('ROSBAG STOPPED EARLY - cancelling controller')
                time.sleep(.15)
            rc=controller.returncode
            thread.join(timeout=5)
            time.sleep(1.0) # capture final stationary samples before closing recorder
        except KeyboardInterrupt:
            interrupted=True; print('CANCELLED - stopping controller and recorder',flush=True)
        finally:
            stop(controller)
            if thread is not None: thread.join(timeout=5)
            stop(bag)
    if not (run/'rosbag/metadata.yaml').is_file():
        raise RuntimeError('Rosbag metadata missing: '+str(run))
    result=subprocess.run(['ros2','bag','info',str(run/'rosbag')],text=True,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=30)
    (run/'rosbag_info.txt').write_text(result.stdout)
    print(result.stdout,flush=True)
    counts={}
    for db in (run/'rosbag').glob('*.db3'):
        with sqlite3.connect(str(db)) as con:
            for topic,n in con.execute('SELECT topics.name,COUNT(messages.id) FROM topics LEFT JOIN messages ON topics.id=messages.topic_id GROUP BY topics.name'):
                counts[topic]=counts.get(topic,0)+n
    (run/'rosbag_topic_counts.json').write_text(json.dumps(counts,indent=2))
    missing=[t for t in CORE+paths+COPIES if counts.get(t,0)==0]
    logtext=(run/'controller.log').read_text(errors='replace')
    complete=rc==0 and '10 LAPS COMPLETED: PASS' in logtext
    bag_ok=not missing and counts.get(COPIES[0],0)>=13 and result.returncode==0
    print('OUTPUT:',run,flush=True)
    print('ENDURANCE:', 'PASS' if complete else 'NOT PASSED', '| ROSBAG:', 'PASS (required topics present)' if bag_ok else 'CHECK REQUIRED',flush=True)
    if missing: print('Missing/empty bag topics:',missing,flush=True)
    return 130 if interrupted else (0 if complete and bag_ok else 1)

if __name__=='__main__':
    try: sys.exit(main())
    except Exception as e: print('ENDURANCE LAUNCH FAILED:',e,flush=True); sys.exit(1)
