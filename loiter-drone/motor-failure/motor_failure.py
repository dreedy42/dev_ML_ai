"""Kill a motor in ArduPilot's simulator and see how each layout lands.

Needs pymavlink, the ArduCopter 4.7.3 SITL binary and copter.parm in one folder (Linux):
  https://firmware.ardupilot.org/Copter/stable/SITL_x86_64_linux_gnu/arducopter  (save as ac_stable)
  https://raw.githubusercontent.com/ArduPilot/ardupilot/Copter-4.7.3/Tools/autotest/default_params/copter.parm

Run: python motor_failure.py full|esc|octo|A WORKERS FOLDER
full: every motor in turn. octo: every motor of the light flat eight in turn. A: the same for the all-criteria design. esc: all four motors on one 4-in-1 ESC of the X8 at once.
Each run climbs to 12 m, kills the motor, waits 2 s and commands LAND.
"fwd+wind" is 6 m/s forward in a 7 m/s wind, with the drone 15% over its planned weight.
A 1000+ motor number is a mask: 1015 is motors 1 to 4, 1240 is motors 5 to 8.
Masses, thrust and power come from sizing/size.py, or sizing/endurance.py for the flat eight. Inertias and drag are estimates, and
the simulator's stock tuning is used.
"""
import json,os,subprocess,sys,time,shutil,math,itertools,csv
from concurrent.futures import ProcessPoolExecutor
from pymavlink import mavutil
os.environ['MAVLINK20']='1'
D=os.path.abspath(sys.argv[3])
# name: model, FRAME_CLASS, n, mass, T/W, hoverW, radius m, disc m2, Ixx, Izz
L={'A':('octa',3,8,4.34,4.2,345,.557,8*math.pi*.2032**2,.17,.31),
   'octo':('octa',3,8,2.61,6.9,175,.557,8*math.pi*.2032**2,.17,.32),
   'quad':('x',1,4,2.29,3.4,195,.325,4*math.pi*.1778**2,.04,.07),
   'hex': ('hexax',2,6,2.834,3.46,250,.3475,6*math.pi*.1651**2,.06,.11),
   'x8':  ('octa-quad',4,8,2.744,4.9,292,.325,4*math.pi*.1778**2,.062,.115)}
def run(job):
    idx,name,motor,scen,heavy=job
    model,fc,n,m,tw,W,r,area,ix,iz=L[name]
    m*=heavy;tw/=heavy;W*=heavy**1.5
    d=f'{D}/run{idx}';shutil.rmtree(d,ignore_errors=True);os.makedirs(d)
    json.dump(dict(mass=m,diagonal_size=r,refVoltage=22.2,refCurrent=W/22.2,refAlt=30,maxVoltage=25.2,hoverThrOut=1/tw,
        disc_area=area,moment_inertia=[ix*heavy,ix*heavy,iz*heavy],num_motors=n,refBatRes=0.03,battCapacityAh=4.0),open(d+'/f.json','w'),indent=1)
    open(d+'/p.parm','w').write(f"""FRAME_CLASS {fc}
FRAME_TYPE {0 if name in('octo','A') else 1}
MOT_BAT_VOLT_MAX 25.2
MOT_BAT_VOLT_MIN 19.8
MOT_THST_HOVER {1/tw:.3f}
SIM_BATT_VOLTAGE 23.5
SIM_BATT_CAP_AH 4
ARMING_SKIPCHK -1
ARMING_CHECK 0
FS_THR_ENABLE 0
FS_GCS_ENABLE 0
WP_YAW_BEHAVIOR 0
FENCE_ENABLE 0
SIM_WIND_SPD {7 if 'wind' in scen else 0}
SIM_WIND_TURB {2 if 'wind' in scen else 0}
SIM_WIND_DIR 60
""")
    p=subprocess.Popen([D+'/ac_stable','-S','-I',str(idx),'--model',f'{model}:f.json','--speedup','10','--home','40,-86,190,0','--defaults',f'{D}/copter.parm,{d}/p.parm','--wipe'],cwd=d,stdout=open(d+'/log','w'),stderr=subprocess.STDOUT)
    res=dict(layout=name,motor=motor,scen=scen,heavy=heavy,result='')
    try:
        for _ in range(25):
            try: c=mavutil.mavlink_connection(f'tcp:127.0.0.1:{5760+10*idx}',source_system=255,retries=1);break
            except Exception: time.sleep(.3)
        c.wait_heartbeat(timeout=30)
        for mid,hz in((30,50),(32,50),(164,50),(74,10)):
            c.mav.command_long_send(1,1,511,0,mid,1e6/hz,0,0,0,0,0)
        def st(): return c.messages.get('LOCAL_POSITION_NED')
        t0=time.time(); 
        while time.time()-t0<60:
            c.mav.set_mode_send(1,1,4);c.mav.command_long_send(1,1,400,0,1,0,0,0,0,0,0)
            e=time.time()+1
            while time.time()<e: c.recv_match(blocking=True,timeout=.2)
            if c.motors_armed() and c.flightmode=='GUIDED': break
        else: res['result']='no arm';return res
        c.mav.command_long_send(1,1,22,0,0,0,0,0,0,0,12)
        ts=None;T=lambda:c.messages['LOCAL_POSITION_NED'].time_boot_ms/1e3 if 'LOCAL_POSITION_NED' in c.messages else 0
        texts=[]
        def step():
            x=c.recv_match(blocking=True,timeout=3)
            if x is None: raise RuntimeError('silent')
            if x.get_type()=='STATUSTEXT': texts.append(x.text)
            return x
        s=T()
        lt=-9
        while -(st().z if st() else 0)<11.5:
            step()
            if T()-lt>2 and -(st().z if st() else 0)<1:
                lt=T();c.mav.set_mode_send(1,1,4);c.mav.command_long_send(1,1,400,0,1,0,0,0,0,0,0);c.mav.command_long_send(1,1,22,0,0,0,0,0,0,0,12)
            if T()-s>120: res['result']='no takeoff';return res
        def vel(vx):
            c.mav.set_position_target_local_ned_send(0,1,1,1,0b010111000111,0,0,0,vx,0,0,0,0,0,0,0)
        s=T();
        lastv=0
        while T()-s<8:
            step()
            if 'fwd' in scen and T()-lastv>.5: vel(6);lastv=T()
        z0=-st().z; pre=max(0,0)
        c.mav.param_set_send(1,1,b'SIM_ENGINE_MUL',0.0,9)
        c.mav.param_set_send(1,1,b'SIM_ENGINE_FAIL',float(motor-1000 if motor>=1000 else 1<<motor),9)
        s=T();landed=False;tilt=yr=0;zmin3=z0;vz=0;vh=0;last=None;sentland=False;tl=None;alt=z0;hist=[];p0=None;drift=0
        while T()-s<90:
            x=step();k=x.get_type();now=T()-s
            if 'fwd' in scen and now<2 and T()-lastv>.5: vel(6);lastv=T()
            if now>2 and not sentland or (sentland and c.flightmode!='LAND' and now>3 and int(now*2)!=last):
                c.mav.set_mode_send(1,1,9);sentland=True;last=int(now*2)
            if k=='SIMSTATE':
                t=math.degrees(math.acos(max(-1,min(1,math.cos(x.roll)*math.cos(x.pitch)))));
                if alt>.3: tilt=max(tilt,t)
            if k=='ATTITUDE' and alt>.3: yr=max(yr,abs(math.degrees(x.yawspeed)))
            if k=='LOCAL_POSITION_NED':
                alt=-x.z;hist.append((now,alt,x.vz,math.hypot(x.vx,x.vy)))
                if now<4: zmin3=min(zmin3,alt)
                if p0 is None: p0=(x.x,x.y)
                drift=max(drift,math.hypot(x.x-p0[0],x.y-p0[1]))
            if not c.motors_armed() and now>1: landed=True;break
        near=[h for h in hist if h[1]<1.2]
        i=next((j for j,h in enumerate(hist) if h[1]<.35),len(hist)-1)
        w=hist[max(0,i-15):i+1]
        res.update(tilt=round(tilt),yawrate=round(yr),drop=round(z0-zmin3,1),drift=round(drift),vz=round(max(h[2] for h in w),1),vh=round(max(h[3] for h in w),1),t=round(hist[i][0],1),
            msgs='|'.join(sorted({a for a in texts if any(q in a for q in('Thrust','Crash','Yaw','SIM Hit'))}))[:160])
        res['result']='landed' if landed and tilt<60 and res['vz']<1.5 and 'Crash' not in res['msgs'] else 'CRASH' if tilt>=60 or res['vz']>=2.5 or 'Crash' in res['msgs'] else 'hard/unclear'
    except Exception as e: res['result']='err '+repr(e)[:80]
    finally: p.kill();p.wait()
    return res
if __name__=='__main__':
    if sys.argv[1]=='A': jobs=[(80+i,sys.argv[1],i//2,('hover','fwd+wind')[i%2],(1,1.15)[i%2]) for i in range(16)]
    elif sys.argv[1]=='octo': jobs=[(60+i,'octo',i//2,('hover','fwd+wind')[i%2],(1,1.15)[i%2]) for i in range(16)]
    elif sys.argv[1]=='esc': jobs=[(51,'x8',1015,'hover',1),(52,'x8',1240,'hover',1),(53,'x8',1015,'fwd+wind',1.15),(54,'x8',1240,'fwd+wind',1.15)]
    elif sys.argv[1]=='t': jobs=[(1,'quad',9,'hover',1),(2,'hex',9,'hover',1),(3,'x8',9,'hover',1),(4,'quad',0,'hover',1),(5,'hex',0,'hover',1),(6,'x8',0,'hover',1)]
    else:
        jobs=[(n,)+ (l,m,s,h) for n,(l,m,s,h) in enumerate([(l,m,s,h) for l in L for m in range(L[l][2]) for s in('hover','fwd','fwd+wind') for h in(1,1.15) if (s,h) in {('hover',1),('fwd+wind',1.15 if l!='quad' else 1)}],1)]
    k=['layout','heavy','scen','motor','result','tilt','yawrate','drop','drift','vz','vh','t','msgs']
    fh=open(D+f'/res_{sys.argv[1]}.csv','w');w=csv.DictWriter(fh,k,extrasaction='ignore');w.writeheader()
    with ProcessPoolExecutor(int(sys.argv[2])) as ex:
        for r in ex.map(run,jobs): w.writerow(r);fh.flush();print({a:r.get(a) for a in k} if sys.argv[1]=='t' else '',end='\n' if sys.argv[1]=='t' else '',flush=True)
