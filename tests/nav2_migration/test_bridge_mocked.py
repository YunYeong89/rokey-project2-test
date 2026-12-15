import ast
from collections import deque
import json
from pathlib import Path
import threading
import time
from types import SimpleNamespace as NS
import uuid

import cv2
import math
import numpy as np
import pytest

from nav2_runtime import ActionPool, Gate, status_matches, worker_status
from ros_doubles import install, Node, Value, OccupancyGrid, Twist, Path as NavPath, ActionClient, action, NavigateGoal

ROOT=Path(__file__).resolve().parents[2]


@pytest.fixture
def bridge(monkeypatch):
    install(monkeypatch)
    tree=ast.parse((ROOT/'int4/mission_bridge.py').read_text())
    cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='Bridge')
    ns={'Node':Node,'ActionPool':ActionPool,'Gate':Gate,'status_matches':status_matches,
        'String':Value,'Bool':Value,'threading':threading,'uuid':uuid,'time':time,'math':math,
        'np':np,'cv2':cv2,'json':json,'deque':deque,'Twist':Twist,'Path':NavPath,
        'OccupancyGrid':OccupancyGrid,'NavigateToPose':action(NavigateGoal),
        'ActionClient':ActionClient,'ActionServer':lambda *a,**k:None,'ReentrantCallbackGroup':lambda:None,
        'VictimCandidate':Value,'Odometry':Value,'Image':Value,'LaserScan':Value,'Q':None,'LATCH':None,
        'A':NS(stuck=None,map_hz=1,home=[3.4,1.25],home2=[8.0,-1.6],stuck_time=20.0),'rclpy':NS(ok=lambda:True),
        'CancelResponse':NS(ACCEPT=1),'GoalStatus':NS(STATUS_SUCCEEDED=4),'clean':lambda m:m}
    exec(compile(ast.Module(body=[cls],type_ignores=[]),'bridge_class_only','exec'),ns)
    node=ns['Bridge']()
    node.inputs_report=(True,time.monotonic())
    return node


def acknowledge(node,gate=None,idle=False,healthy=True):
    gate=gate or node.gate
    text=worker_status(gate,idle=idle,healthy=healthy)
    node.worker_reports={name:(text,time.monotonic()) for name in ('planner','follower')}


def test_initial_state_is_closed(bridge):
    assert bridge.mode=='stop' and not bridge.gate.enabled
    cmd=Twist();cmd.linear.x=.5
    count=len(bridge.cmd.messages)
    bridge.relay_velocity(cmd)
    assert len(bridge.cmd.messages)==count


def test_only_current_healthy_epoch_can_forward_exploration(bridge):
    bridge.set_mode('explore');acknowledge(bridge)
    cmd=Twist();cmd.linear.x=.5
    bridge.relay_velocity(cmd)
    assert bridge.cmd.messages[-1].linear.x==.5
    acknowledge(bridge,Gate('old-session',bridge.gate.epoch,True))
    count=len(bridge.cmd.messages);bridge.relay_velocity(cmd)
    assert len(bridge.cmd.messages)==count
    bridge.tick();assert bridge.cmd.messages[-1].linear.x==0


def test_worker_heartbeat_loss_closes_output(bridge):
    bridge.set_mode('explore');acknowledge(bridge)
    text,_=bridge.worker_reports['follower']
    bridge.worker_reports['follower']=(text,time.monotonic()-5)
    cmd=Twist();cmd.linear.x=.4
    count=len(bridge.cmd.messages);bridge.relay_velocity(cmd)
    assert len(bridge.cmd.messages)==count
    bridge.tick();assert bridge.cmd.messages[-1].linear.x==0


def test_old_disabled_ack_does_not_authorize_handoff(bridge):
    old=bridge.gate
    bridge.set_mode('explore');bridge.set_mode('stop')
    acknowledge(bridge,old,idle=True)
    assert not bridge.workers_ready(idle=True)
    acknowledge(bridge,idle=False)
    assert not bridge.workers_ready(idle=True)
    acknowledge(bridge,idle=True)
    assert bridge.workers_ready(idle=True)


def test_sensor_loss_closes_normal_nav_output(bridge):
    ticket=bridge.nav1_pool.send(bridge.nav,object())
    bridge.nav.accept();bridge.nav1_ticket=ticket;bridge.set_mode('nav')
    cmd=Twist();cmd.linear.x=.5
    bridge.relay_velocity(cmd);assert bridge.cmd.messages[-1].linear.x==.5
    bridge.inputs_report=(False,time.monotonic())
    count=len(bridge.cmd.messages);bridge.relay_velocity(cmd)
    assert len(bridge.cmd.messages)==count
    bridge.tick();assert bridge.cmd.messages[-1].linear.x==0


def test_canceling_old_handle_does_not_stop_new_owner(bridge):
    bridge.current_robot1_handle=object();bridge.set_mode('explore')
    bridge.cancel_robot1(object())
    assert bridge.mode=='explore'
    bridge.cancel_robot1(bridge.current_robot1_handle)
    assert bridge.mode=='stop' and not bridge.gate.enabled


def test_forward_cancels_a_late_accepted_goal(bridge):
    flag=[True];outputs=[];accepts=[]
    handle=NS(request=NavigateGoal())
    thread=threading.Thread(target=lambda:outputs.append(bridge.forward(bridge.nav,handle,lambda:flag[0],lambda:accepts.append(True))),daemon=True)
    thread.start()
    deadline=time.monotonic()+1
    while not bridge.nav.requests and time.monotonic()<deadline:time.sleep(.001)
    assert bridge.nav.requests
    flag[0]=False
    time.sleep(.03)
    goal=bridge.nav.accept()
    assert goal.cancels
    goal.finish(5)
    thread.join(1)
    assert not thread.is_alive() and outputs==[False] and not accepts
    assert bridge.nav1_pool.idle


def test_sentinel_handoff_preserves_first_goal_exploration(bridge,monkeypatch):
    class Handle:
        def __init__(self,x):
            self.request=NavigateGoal();self.request.pose.pose.position.x=x
            self.request.pose.pose.position.y=x
            self.is_cancel_requested=False;self.status=None
        def succeed(self):self.status='success'
        def canceled(self):self.status='canceled'
        def abort(self):self.status='abort'
    bridge.xy=(0,0)
    bridge.wait_for_handoff=lambda alive:True
    # Only replace the class method's time object, not the shared time module.
    namespace=bridge.execute.__func__.__globals__
    namespace['time']=NS(monotonic=time.monotonic,sleep=lambda seconds:setattr(bridge,'xy',(1.1,0)))
    first=Handle(-50)
    bridge.execute(first)
    assert first.status=='success' and bridge.mode=='explore'
    epoch=bridge.gate.epoch
    bridge.explored=True
    second=Handle(-51)
    bridge.execute(second)
    assert second.status=='success' and bridge.mode=='stop'
    assert bridge.gate.epoch==epoch+1


def test_stuck_exploration_is_freed_directly_then_resumed(bridge):
    bridge.set_mode('explore');epoch=bridge.gate.epoch
    bridge.xy,bridge.yaw=(1.0,1.0),0.0
    bridge.wait_for_handoff=lambda alive:(bridge.set_mode('stop'),True)[1]
    calls=[];bridge.break_free=lambda k,n,alive:calls.append((k,n,bridge.freeing,bridge.mode))
    w=dict(xy=None,yaw=0.0,t=0.0,n=0,bad=None)
    bridge.watch_stuck(w,lambda:True)
    bridge.now_ns+=19*10**9;bridge.watch_stuck(w,lambda:True);assert not calls
    bridge.now_ns+=2*10**9;bridge.watch_stuck(w,lambda:True)
    assert calls==[(1,1,True,'stop')]
    assert not bridge.freeing and bridge.mode=='explore' and bridge.gate.epoch==epoch+2


def test_turning_or_walking_is_not_stuck(bridge):
    bridge.xy,bridge.yaw=(1.0,1.0),0.0;bridge.break_free=lambda *a:pytest.fail('freed')
    w=dict(xy=None,yaw=0.0,t=0.0,n=0,bad=None)
    for k in range(10):
        bridge.yaw=k*.6;bridge.now_ns+=15*10**9;bridge.watch_stuck(w,lambda:True)


def test_home_is_retried_until_it_succeeds_and_stops_on_cancel(bridge):
    bridge.bot[2]['xy']=(0,0);out=[False,False,True];freed=[]
    bridge.forward=lambda *a,**k:out.pop(0)
    bridge.break_free=lambda k,n,alive:freed.append((k,n))
    assert bridge.go_home(2,bridge.nav2,None,lambda:True) and freed==[(2,1),(2,2)]
    bridge.forward=lambda *a,**k:False
    flag=[True];bridge.break_free=lambda *a:flag.__setitem__(0,False)
    assert not bridge.go_home(2,bridge.nav2,None,lambda:flag[0])
