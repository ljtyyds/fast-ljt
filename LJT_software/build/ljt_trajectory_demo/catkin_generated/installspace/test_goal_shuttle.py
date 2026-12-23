#!/usr/bin/env python3
"""Integration harness. Accessible only inside run_sim.sh loopback namespace."""
import json
import math
import os
import signal
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path

if (os.environ.get('ROS_MASTER_URI')!='http://127.0.0.1:21457' or
        os.environ.get('PARENT_NET',os.readlink('/proc/self/ns/net'))==os.readlink('/proc/self/ns/net') or
        socket.if_nameindex()!=[(1,'lo')]):
    sys.exit('Use run_sim.sh shuttle in the private test namespace')

sys.path.insert(0,str(Path(__file__).resolve().parent))
import goal_shuttle as g
import rospy
from mavros_msgs.msg import PositionTarget, State
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header, Int32

out=Path(sys.argv[1])
here=Path(__file__).resolve().parent


def sensor(name):
    rospy.init_node(name,disable_rosout=True)
    def pub(key,typ):
        return rospy.Publisher(key,typ,queue_size=2)
    def sub(key,typ):
        return rospy.Subscriber(key,typ,lambda m:None,queue_size=1)
    od=Odometry()
    od.header.frame_id='world'
    pos=od.pose.pose.position
    pos.z=1.65
    od.pose.pose.orientation.w=od.pose.pose.orientation.z=math.sqrt(.5)
    vel=od.twist.twist.linear
    cloud=create_cloud_xyz32(Header(frame_id='world'),[(x,y,0.) for x in range(-4,5) for y in range(-4,5)])
    refs=[]
    if name=='mavros':
        state=pub(g.STATE,State)
        refs.append(sub(g.OUT,PositionTarget))
    elif name=='laserMapping':
        raw=pub('/Odometry',Odometry)
        source=pub('/cloud_registered',PointCloud2)
    elif name=='tobe_grid':
        refs.extend([sub('/cloud_registered',PointCloud2),sub(g.ODOM,Odometry)])
        grid=pub(g.MAP,g.mapodom)
    elif name=='odom_frequency_conversion':
        refs.append(sub('/Odometry',Odometry))
        last=[]
        def receive(m):
            last[:]=[m]
        refs.append(rospy.Subscriber(g.OUT,PositionTarget,receive,queue_size=1))
        odom=pub(g.ODOM,Odometry)
    else:
        raise ValueError(name)
    prev=g.now()
    while not rospy.is_shutdown():
        t=g.now()
        dt,prev=min(t-prev,.04),t
        od.header.stamp=rospy.Time.now()
        if name=='mavros':
            guided=(out/'guided').exists()
            state.publish(State(header=Header(stamp=rospy.Time.now()),connected=True,armed=guided,
                                mode='GUIDED' if guided else 'ACRO'))
        elif name=='laserMapping':
            raw.publish(od)
            source.publish(cloud)
        elif name=='tobe_grid':
            obstacle=(out/'obstacle').exists()
            pts=create_cloud_xyz32(Header(frame_id='world'),[json.loads((out/'wall_point').read_text())]) if obstacle else cloud
            grid.publish(g.mapodom(Odometry=od,pointcloud=pts))
        else:
            if last and last[0].type_mask==0:
                m=last[0]
                for k in 'xyz':
                    q,v=getattr(pos,k),getattr(vel,k)
                    v+=(30*(getattr(m.position,k)-q)+9*(getattr(m.velocity,k)-v))*dt
                    setattr(vel,k,v)
                    setattr(pos,k,q+v*dt)
            else:
                # Simulate realistic 100Hz finite-diff hover velocity jitter (~0.11 m/s > old 0.08).
                vel.x,vel.y,vel.z=.09,.06,.02
            if not (out/'drop').exists():
                odom.publish(od)
        time.sleep(.01 if name=='odom_frequency_conversion' else .06)


def test():
    processes=[]
    def start(args,name):
        with (out/(name+'.log')).open('w') as log:
            p=subprocess.Popen(args,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            processes.append(p)
        return p
    def cleanup():
        for p in processes:
            if p.poll() is None:
                os.killpg(p.pid,signal.SIGINT)
        for p in processes:
            try:
                p.wait(3)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid,signal.SIGTERM)
    def wait(pred,seconds=12):
        end=g.now()+seconds
        while not pred():
            if g.now()>end:
                raise RuntimeError('Timed out. Inspect '+str(out))
            time.sleep(.05)
    def verify(value,reason):
        if not value:
            raise AssertionError(reason)

    try:
        rospy.init_node('test_goal_shuttle',disable_rosout=True)
        # Same vendor binaries. Limit only the simulated RRT* memory pool.
        from rospkg import RosPack
        src=Path(RosPack().get_path('gcopter'))/'launch/global_planning.launch'
        launch=out/'isolated_planner.launch'
        xml=src.read_text()
        verify('10000000' in xml,'Check vendor RRT pool')
        launch.write_text(xml.replace('10000000','50000'))
        start(['roslaunch',str(launch)],'planner')
        start(['roslaunch','gcopter','traj.launch'],'traj')
        start(['roslaunch','posctrl','posctrl.launch'],'posctrl')
        for n in ['mavros','laserMapping','tobe_grid','odom_frequency_conversion']:
            start([sys.executable,str(Path(__file__).resolve()),str(out),n],n)
        feed=g.Feed()
        def ready():
            try:
                g.check_graph(None)
                feed.snapshot(False)
                return True
            except RuntimeError:
                return False
        wait(ready,22)
        print('Simulated ground',feed.status(),flush=True)
        start(['roslaunch','goal_rc','goal_rc.launch'],'goal_rc')
        wait(lambda:g.graph()[0].get(g.GOAL)==[g.RC])
        subprocess.run([sys.executable,str(here/'goal_source_switch.py'),'demo'],
                       input='GROUND\n',text=True,check=True,timeout=16)
        g.validate_session()
        competing=rospy.Publisher(g.GOAL,g.PoseStamped,queue_size=1)
        try:
            g.check_graph(None)
        except RuntimeError as e:
            verify(g.GOAL in str(e),str(e))
        else:
            raise AssertionError('Competitor accepted')
        competing.unregister()
        wait(ready)
        report={'goal_rc_conflict_guard':'PASS'}
        goals=[]
        received=rospy.Subscriber(g.GOAL,g.PoseStamped,lambda m:goals.append(g.coords(m.pose.position)),queue_size=10)
        events=[]
        def trace(m,k):
            if last_state.get(k)!=m.data:
                last_state[k]=m.data
                events.append((g.now(),k,m.data))
        last_state={}
        traces=[rospy.Subscriber(k,Int32,trace,k,queue_size=100) for k in (g.PLAN,g.CTRL)]
        app=g.Shuttle(feed)
        opt=g.options(2.,1,'body',.55,0.,'hold')
        (out/'guided').touch()
        wait(lambda:feed.data[g.CTRL][1]==1)
        time.sleep(.5)
        verify(not goals,'Goal sent before go')
        verify(app.execute(opt),'round trip incomplete')
        transitions=[value for _,key,value in events if key==g.PLAN]
        control=[value for _,key,value in events if key==g.CTRL]
        print('Transitions:',transitions,control,flush=True)
        verify(2 in transitions and 5 in transitions and transitions[-1]==1,'Missing planning transitions')
        verify(control.count(2)>=2 and control[-1]==1,'Missing control transitions')
        report['planner']=transitions
        report['controller']=control
        print('Goals:',goals,flush=True)
        verify(len(goals)==2 and math.dist(goals[0],(0.,2.,1.65))<.01 and
               math.dist(goals[1],(0.,0.,1.65))<.01,'unexpected height, heading or publish count')
        report['shuttle_2m_any_height']='PASS'
        report['goals']=list(goals)
        app.show((0.,0.,1.65),0.)
        time.sleep(.15)
        verify(len(goals)==2,'Preview published a goal')
        # Cancel on the outward leg. No subsequent leg may be commanded.
        def cancel_outward():
            wait(lambda:len(goals)==3)
            app.stop()
        threading.Thread(target=cancel_outward,daemon=True).start()
        verify(not app.execute(g.options(.8,2,'world',.5,0.,'hold')),'stop ignored')
        verify(len(goals)==3,'stop sent another leg')
        report['preview_and_stop']='PASS'
        app.cancel.clear()
        current=feed.data[g.ODOM][1][0]
        (out/'wall_point').write_text(json.dumps([current[0],current[1]+2.,current[2]]))
        def fault(name,expected,feed):
            app.feed=feed
            before=len(goals)
            try:
                app.execute(opt)
            except RuntimeError as exc:
                print(name,exc,flush=True)
                verify(expected in str(exc),str(exc))
            else:
                raise AssertionError('Fault ignored: '+name)
            time.sleep(.2)
            verify(len(goals)==before+1,'Unexpected goal count after fault')
            report[name]='PASS'
        (out/'obstacle').touch()
        time.sleep(.35)
        fault('obstacle_error_guard','障碍',feed)
        (out/'obstacle').unlink()
        # Reuse the SAME Feed instance after fault to verify clean recovery.
        wait(lambda:g.MAP in feed.data and feed.data[g.MAP][1]>1,5)
        verify(feed.fault is not None,'fault should stay visible in status until next go')
        def lose_odom():
            wait(lambda:len(goals)>=5)
            time.sleep(.4)
            (out/'drop').touch()
        threading.Thread(target=lose_odom,daemon=True).start()
        fault('odom_dropout_guard',g.ODOM,feed)
        report['fault_recovery_reuse_feed']='PASS'
        # Resume feedback in this simulated world, wait until the already accepted
        # leg is over, then test the real RC source restore on simulated ground.
        (out/'drop').unlink()
        wait(lambda:feed.data[g.PLAN][1]==1 and feed.data[g.CTRL][1]==1,18)
        (out/'guided').unlink()
        wait(lambda:feed.data[g.CTRL][1]==0)
        for pub in (app.dest,app.point,app.marker):
            pub.unregister()
        wait(lambda:not g.graph()[0].get(g.GOAL))
        subproc=subprocess.run([sys.executable,str(here/'goal_source_switch.py'),'restore'],
                               input='RESTORE\n',text=True,check=True,timeout=20)
        g.check_graph(g.RC)
        verify(not g.SESSION.exists(),'session not cleared')
        report['goal_rc_restore']='PASS'
        import xmlrpc.client
        node=g.rosgraph.Master(rospy.get_name()).lookupNode(g.RC)
        xmlrpc.client.ServerProxy(node).shutdown(rospy.get_name(),'end isolated test')
        wait(lambda:not g.graph()[0].get(g.GOAL))
        print(json.dumps(report),flush=True)
        (out/'summary.json').write_text(json.dumps(report,indent=2))
    finally:
        cleanup()


if __name__=='__main__':
    if len(sys.argv)==3:
        sensor(sys.argv[2])
    else:
        test()
