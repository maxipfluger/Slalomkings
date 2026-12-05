"""Deterministic software simulation: ideal camera + raycast LiDAR + real tracker.

No ROS nodes, publishers, hardware, YOLO inference, noise or recorded truth here.
The sensor frame is calibrated to the vehicle frame (yaw_offset_deg=0).
"""
import math

import pytest
from slalom_interfaces.msg import Cone
from slalom.driver import SlalomBrain
from slalom.sim import step, visible_cones
from slalom.tracker import ConeTracker

Y,R,P = Cone.YELLOW,Cone.RED,Cone.PINK
BEAMS=720
INC=2*math.pi/BEAMS
RAYS=[(math.cos(-math.pi+i*INC),math.sin(-math.pi+i*INC)) for i in range(BEAMS)]


def scan_for(cones,x,y,yaw):
    ranges=[float('inf')]*BEAMS
    c,s=math.cos(yaw),math.sin(yaw)
    for _,cx,cy in cones:
        dx,dy=cx-x,cy-y
        fx,fy=c*dx+s*dy,-s*dx+c*dy
        distance=math.hypot(fx,fy)
        if distance <= 0.05 or distance > 2.4:
            continue
        angle=math.atan2(fy,fx)
        center=round((angle+math.pi)/INC)
        half=math.ceil(math.asin(0.05/distance)/INC)+1
        for raw in range(center-half,center+half+1):
            i=raw%BEAMS
            ux,uy=RAYS[i]
            projection=fx*ux+fy*uy
            disc=projection*projection-distance*distance+0.05**2
            if projection>0 and disc>=0:
                ranges[i]=min(ranges[i],projection-math.sqrt(disc))
    return ranges


def run_course(colors,hz,rule='color'):
    course=[(color,1.5+1.5*i,0.0) for i,color in enumerate(colors)]
    course.append((P,1.5+1.5*len(colors),0.0))
    brain=SlalomBrain(side_rule=rule,offset=0.5,min_lookahead=0.7,
                      new_cone_jump=0.5,pass_max_x=1.5,ignore_frames=0,
                      pink_after=len(colors) if rule=='color' else len(colors)-1,pink_max_y=0.5,clear_frames=6,
                      wall_dist=0.0,color_search_steer=1.0)
    brain.start()
    tracker=ConeTracker(yaw_offset_deg=0.0,visibility_age=rule=='color',publish_rear=rule=='color')
    x=y=yaw=speed=steer=0.0
    next_camera=0.0
    closest=float('inf')
    sides={}
    states=[]
    stops=[]
    selections=[]
    dt=0.01
    for tick in range(9000):
        old_x=x
        x,y,yaw=step(x,y,yaw,speed,steer,brain.wheelbase,dt)
        closest=min(closest,*(math.hypot(x-cx,y-cy) for _,cx,cy in course))
        for i,(_,cx,cy) in enumerate(course[:-1]):
            if i not in sides and old_x < cx <= x:
                sides[i]='left' if y>cy else 'right'
        if tick%10==0:
            tracker.update_scan(-math.pi,INC,0.02,12.0,scan_for(course,x,y,yaw))
        now=tick*dt
        if now+1e-9>=next_camera:
            camera=visible_cones(course,x,y,yaw,math.radians(70),3.0)
            fused=tracker.update_camera(camera)
            u=brain.update([(color,cx,cy) for color,cx,cy,conf in fused
                            if not(rule=='color' and conf<0.9 and (color in (Y,R) or abs(cy)>1.2))],1/hz)
            selection=(brain.passed,brain.color_target_start_x)
            if not selections or selections[-1]['key']!=selection:
                selections.append(dict(key=selection,t=now,pose=(x,y,yaw),side=brain.side,
                                       target=brain.color_target,fused=fused,camera=camera,
                                       tracks=[(t.id,t.color,t.x,t.y,t.missed,t.cam_age) for t in tracker.tracks]))
            if u is None and speed>0 and brain.state!='DONE':
                stops.append(dict(t=now,pose=(x,y,yaw),target=brain.color_target,
                                  target_start=brain.color_target_start_x,
                                  misses=brain.color_target_misses,
                                  camera=camera,fused=fused))
            speed=0.0 if u is None else 0.3
            steer=0.0 if u is None else u*brain.max_steer
            key=(brain.state,brain.passed)
            if not states or states[-1]!=key:
                states.append(key)
            next_camera+=1/hz
        if brain.state=='DONE':
            break
    return dict(state=brain.state,passed=brain.passed,closest=closest,
                sides=[sides.get(i,'never reached') for i in range(len(colors))],
                endpoint_distance=math.hypot(course[-1][1]-x,y),
                x=x,endpoint_x=course[-1][1],seconds=(tick+1)*dt,states=states,stops=stops,selections=selections)


@pytest.mark.parametrize('hz',[11,20])
@pytest.mark.parametrize('colors',[[Y,Y],[R,R],[Y,R],[R,Y],[Y,R,Y],[R,R,Y],[Y,R,R],[Y,R,Y,R,Y]])
def test_color_course_with_fused_sensors(colors,hz):
    result=run_course(colors,hz)
    print(result)
    assert result['passed']==len(colors),result
    assert result['state']=='DONE',result
    assert result['sides']==['left' if c==Y else 'right' for c in colors],result
    assert result['closest']>0.15,result
    assert result['x']<result['endpoint_x'] and 0.4<result['endpoint_distance']<1.0,result
