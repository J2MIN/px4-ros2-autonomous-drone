"""ROS 2 annotated MJPEG + local web dashboard, no video recording."""
import collections
import glob
import json
import os
import re
import shutil
import signal
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, PointCloud2
from std_msgs.msg import String
from std_srvs.srv import SetBool
from drone_status import DroneStatus
from ground_check import GroundCheck, position
from rs4_person_tracker.geolocate import Camera

class Bridge(Node):
    def __init__(self):
        super().__init__('person_tracker_web')
        self.condition=threading.Condition();self.jpeg=None;self.version=0;self.image_time=None
        self.tracks={};self.gimbal={};self.times=collections.deque(maxlen=60)
        self.create_subscription(CompressedImage,'/person_tracker/annotated/compressed',self.image,1)
        self.create_subscription(String,'/person_tracker/tracks',self.track,10)
        self.create_subscription(String,'/person_tracker/gimbal_status',self.state,10)
        self.client=self.create_client(SetBool,'/person_tracker/enable_gimbal')
        self.manual_pub=self.create_publisher(String,'/person_tracker/manual_cmd',10)
        # 라이다: 최신 포인트클라우드만 보관, 브라우저가 요청할 때만 변환 (보는 사람 없으면 CPU 사용 거의 없음)
        self.cloud=None;self.cloud_time=None;self.cloud_version=0;self.cloud_cache=(None,b'')
        # 라이다 구독은 브라우저가 요청할 때만: 마지막 요청 후 3초 지나면 해제 (보는 사람 없으면 수신·변환 부담 0)
        self.cloud_sub=None;self.cloud_wanted=0.
        self.create_timer(0.5,self.lidar_watch)
        self.drone=DroneStatus(self)
        # 차량 원형 비행 임무: 상태 표시 + 승인 전달 (드론 명령은 target_mission 노드만 보냄)
        self.mission={};self.mission_time=None;self.nonce=0
        self.create_subscription(String,'/target_mission/status',self.mission_cb,10)
        self.mission_pub=self.create_publisher(String,'/target_mission/cmd',10)
        # 지상 실측 화면(/measure)
        self.ground=GroundCheck(Path(__file__).parent/'measurements.json');self.cam_info=None;self.gimbal_pose=None;self.gimbal_time=0.
        self.create_subscription(CameraInfo,'/camera/camera/color/camera_info',lambda m:setattr(self,'cam_info',m),qos_profile_sensor_data)
        self.create_subscription(String,'/person_tracker/gimbal_pose',self.gimbal_pose_cb,10)
    def image(self,msg):
        with self.condition:
            self.jpeg=bytes(msg.data);self.image_time=time.monotonic();self.version+=1
            self.times.append(self.image_time);self.condition.notify_all()
    def track(self,msg):
        with self.condition:self.tracks=json.loads(msg.data)
    def state(self,msg):
        with self.condition:self.gimbal=json.loads(msg.data)
    def gimbal_pose_cb(self,msg):self.gimbal_pose=json.loads(msg.data);self.gimbal_time=time.monotonic()
    def camera(self):
        m=self.cam_info
        return Camera(m.k,m.d,m.width,m.height,bool(self.tracks.get('rotated'))) if m else None
    def measure_state(self):
        cam=self.camera();g=self.gimbal_pose if time.monotonic()-self.gimbal_time<2 else None
        return {'gimbal':g,**(self.ground.report(cam) if cam else {'records':[],'raw':[],'mount':None,'fitted':None})}
    def measure(self,d):
        num=lambda k,a,b:float(d[k]) if type(d.get(k)) in (int,float) and a<=d[k]<=b else None
        if d.get('action')=='delete':
            if type(d.get('id')) is not int:raise ValueError('id must be an integer')
            self.ground.delete(d['id']);return {'success':True}
        if d.get('action') not in ('preview','add'):raise ValueError('action must be preview, add or delete')
        cam=self.camera();g=d.get('gimbal') if d['action']=='add' else None
        if g is None and self.gimbal_pose and time.monotonic()-self.gimbal_time<1:g=[self.gimbal_pose[k] for k in ('yaw','pitch','roll')]
        if cam is None or g is None:return {'success':False,'message':'카메라 또는 짐벌 각도를 받지 못하고 있어요.'}
        if not(isinstance(g,list) and len(g)==3 and all(type(x) in (int,float) and abs(x)<=360 for x in g)):raise ValueError('invalid gimbal')
        r={'u':num('u',0,cam.w),'v':num('v',0,cam.h),'height':num('height',.2,50)}
        if None in r.values():return {'success':False,'message':'렌즈 높이는 0.2~50 m로 입력하세요.'}
        r['gimbal']=g;p=position(cam,r)
        if p is None:return {'success':False,'message':'그 점은 바닥으로 보기엔 너무 수평이에요. 카메라를 더 아래로 숙이세요.'}
        if d['action']=='add':
            r['forward'],r['right']=num('forward',-100,100),num('right',-100,100)
            if r['forward'] is None or r['right'] is None:return {'success':False,'message':'줄자로 잰 앞·오른쪽 거리를 입력하세요.'}
            self.ground.add(r)
        return {'success':True,'forward':p[0],'right':p[1],'depression':p[2],'gimbal':g}
    def mission_cb(self,msg):
        with self.condition:self.mission=json.loads(msg.data);self.mission_time=time.monotonic();self.condition.notify_all()
    def start_mission(self):
        """임무 프로그램이 꺼져 있으면 켜기 (항상 좌표 계산만 하는 상태로 시작)"""
        if subprocess.run(['pgrep','-f',r'^\.venv/bin/python -m rs4_person_tracker\.target_mission'],capture_output=True).returncode==0:
            return {'success':False,'message':'임무 프로그램이 응답하지 않습니다. 라즈베리파이에서 확인하세요.'}
        log=Path.home()/'runlogs';log.mkdir(exist_ok=True)
        with open(log/'mission.log','a') as f:
            subprocess.Popen(['bash',str(Path(__file__).parent/'start-mission.sh')],stdout=f,stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL,start_new_session=True)
        with self.condition:ok=self.condition.wait_for(lambda:self.mission_time is not None and time.monotonic()-self.mission_time<1,timeout=12)
        return {'success':ok,'message':'차량 좌표 계산 켰습니다' if ok else '임무 프로그램이 시작되지 않았습니다.'}
    def feature(self,name,on):
        """기능 켜기/끄기"""
        with self.condition:alive=self.mission_time is not None and time.monotonic()-self.mission_time<2
        if not alive and name=='detect' and on:return self.start_mission()
        return self.mission_cmd('feature',None,name=name,on=on)
    def mission_cmd(self,action,cid,**extra):
        # PIN 없음(2026-12-24 결정): 같은 네트워크의 누구나 명령 가능. 비행 안전 조건은 임무 노드가 검사
        with self.condition:
            if self.mission_time is None or time.monotonic()-self.mission_time>2:return {'success':False,'message':'임무 노드가 실행되지 않았습니다.'}
            self.nonce+=1;nonce=f'{os.getpid()}-{self.nonce}'
        msg=String();msg.data=json.dumps({'action':action,'id':cid,'nonce':nonce,**extra});self.mission_pub.publish(msg)
        with self.condition:
            done=self.condition.wait_for(lambda:(self.mission.get('reply') or {}).get('nonce')==nonce,timeout=2)
            r=self.mission.get('reply') if done else None
        return {'success':r['ok'],'message':r['text']} if r else {'success':False,'message':'임무 노드 응답이 없습니다. 드론 상태를 확인하세요.'}
    def lidar_watch(self):
        want=time.monotonic()-self.cloud_wanted<3.0
        if want and self.cloud_sub is None:
            self.cloud_sub=self.create_subscription(PointCloud2,'/velodyne_points',self.lidar,qos_profile_sensor_data)
        elif not want and self.cloud_sub is not None:
            self.destroy_subscription(self.cloud_sub);self.cloud_sub=None
            with self.condition:self.cloud=None;self.cloud_cache=(None,b'')
    def lidar(self,msg):
        with self.condition:self.cloud=msg;self.cloud_time=time.monotonic();self.cloud_version+=1
    def lidar_bin(self,max_points=6000):
        """탑뷰용 이진 데이터: 헤더 float32[전체 점 수, 데이터 나이(초), 보낸 점 수, 0] + 점마다 float32[x,y,z,intensity]"""
        self.cloud_wanted=time.monotonic()
        with self.condition:msg=self.cloud;stamp=self.cloud_time;version=self.cloud_version
        if msg is None:return None
        age=time.monotonic()-stamp
        if self.cloud_cache[0]!=version:
            off={f.name:f.offset for f in msg.fields}
            raw=np.frombuffer(msg.data,np.uint8).reshape(-1,msg.point_step)
            col=lambda k:raw[:,off[k]:off[k]+4].copy().view('<f4').ravel()
            pts=np.stack([col('x'),col('y'),col('z'),col('intensity') if 'intensity' in off else np.zeros(len(raw),'<f4')],1)
            pts=pts[np.isfinite(pts).all(1)&((pts[:,0]!=0)|(pts[:,1]!=0))]
            total=len(pts)
            if total>max_points:pts=pts[::int(np.ceil(total/max_points))]
            self.cloud_cache=(version,(total,pts.astype('<f4').tobytes(),len(pts)))
        total,body,count=self.cloud_cache[1]
        return np.array([total,age,count,0],'<f4').tobytes()+body
    def snapshot(self):
        with self.condition:
            fps=(len(self.times)-1)/(self.times[-1]-self.times[0]) if len(self.times)>1 else 0
            age=time.monotonic()-self.image_time if self.image_time is not None else None
            snap={'tracks':self.tracks,'gimbal':self.gimbal,'image_age_s':age,'output_fps':fps if age is not None and age<2 else 0}
        snap['system']=system_stats();snap['record']=recordings.active();snap['drone']=self.drone.snapshot()
        with self.condition:snap['mission']=self.mission if self.mission_time and time.monotonic()-self.mission_time<2 else None
        return snap
    def enable(self,enabled):
        if not self.client.wait_for_service(timeout_sec=.3):return {'success':False,'message':'추적 노드가 실행되지 않았습니다.'}
        request=SetBool.Request();request.data=enabled;done=threading.Event()
        future=self.client.call_async(request);future.add_done_callback(lambda _:done.set())
        if not done.wait(2):return {'success':False,'message':'제어 응답 시간 초과. 상태를 확인하세요.'}
        result=future.result();return {'success':result.success,'message':result.message}

_cpu=None
def cpu_watch():
    """1초마다 재서 최근 3초 평균을 보관. 요청할 때 재면 화면을 여러 개 열었을 때 간격이 너무 짧아져 값이 튐"""
    global _cpu
    past=collections.deque(maxlen=4)
    while True:
        try:
            with open('/proc/stat') as f:v=[int(x) for x in f.readline().split()[1:9]]
            past.append((sum(v),v[3]+v[4]));(t0,i0),(t1,i1)=past[0],past[-1]
            if t1>t0:_cpu=round(100*(1-(i1-i0)/(t1-t0)),1)
        except Exception:pass
        time.sleep(1)
def system_stats():
    """라즈베리파이 부하: CPU 사용률(최근 3초 평균), 평균 부하, 온도, 메모리, 팬 속도"""
    out={'cores':os.cpu_count()}
    if _cpu is not None:out['cpu']=_cpu
    out['load']=[round(x,2) for x in os.getloadavg()]
    try:
        with open('/sys/class/thermal/thermal_zone0/temp') as f:out['temp']=round(int(f.read())/1000,1)
    except Exception:pass
    try:
        m={}
        with open('/proc/meminfo') as f:
            for line in f:k,v=line.split(':');m[k]=int(v.split()[0])
        out['mem']=round(100*(1-m['MemAvailable']/m['MemTotal']),1);out['mem_total_gb']=round(m['MemTotal']/1048576,1)
    except Exception:pass
    for fan in glob.glob('/sys/devices/platform/cooling_fan/hwmon/*/fan1_input'):
        try:
            with open(fan) as f:out['fan_rpm']=int(f.read())
        except Exception:pass
    return out

RID=re.compile(r'\d{8}_\d{6}')
class Recordings:
    """컬러·뎁스·라이다 녹화 관리. 녹화는 별도 프로그램(recorder.py)이 하므로 웹 서버를 다시 켜도 끊기지 않음"""
    def __init__(self):
        self.here=Path(__file__).parent;self.root=self.here/'recordings';self.root.mkdir(exist_ok=True);self.lock=threading.Lock();self.job=None
    def run(self,args,nice=False):
        log=Path.home()/'runlogs';log.mkdir(exist_ok=True)
        with open(log/'recorder.log','a') as f:
            return subprocess.Popen((['nice','-n','19'] if nice else [])+[str(self.here/'.venv/bin/python'),*args],cwd=self.here,stdin=subprocess.DEVNULL,stdout=f,stderr=subprocess.STDOUT,start_new_session=True)
    def active(self):
        try:
            s=json.loads((self.root/'.active.json').read_text())
            return s if time.time()-s['time']<5 and b'recorder.py' in Path(f"/proc/{s['pid']}/cmdline").read_bytes() else None
        except (OSError,ValueError,KeyError):return None
    def converting(self):return self.job[0] if self.job and self.job[1].poll() is None else None
    def path(self,name):
        if not isinstance(name,str) or not RID.fullmatch(name) or not (self.root/name).is_dir():raise ValueError('그 녹화를 찾을 수 없습니다.')
        return self.root/name
    def items(self):
        out=[];a=self.active();now=a['name'] if a else None
        for d in sorted((d for d in self.root.iterdir() if RID.fullmatch(d.name)),reverse=True):
            if d.name==now:continue
            try:info=json.loads((d/'info.json').read_text())
            except (OSError,ValueError):info={}
            out.append({'name':d.name,'seconds':info.get('seconds'),'kinds':info.get('kinds',[]),'count':info.get('count',{}),'dropped':info.get('dropped'),'pose':info.get('pose'),'why':info.get('why','비정상 종료'),
                        'bytes':sum(f.stat().st_size for f in d.glob('*.mcap')),'videos':[k for k in ('color','depth','lidar') if (d/f'{k}.mp4').exists()]})
        return {'items':out,'active':a,'converting':self.converting(),'free':shutil.disk_usage(self.root).free}
    def start(self,kinds):
        with self.lock:
            if self.active():return False,'이미 녹화 중입니다.'
            if not kinds:return False,'컬러, 뎁스, 라이다 중 하나는 선택하세요.'
            if shutil.disk_usage(self.root).free<3e9:return False,'저장 공간이 3GB보다 적어요. 오래된 녹화를 지워 주세요.'
            p=self.run(['recorder.py',*kinds]);end=time.monotonic()+12
            while time.monotonic()<end:
                if p.poll() is not None:break
                if self.active():return True,'녹화를 시작했습니다.'
                time.sleep(.1)
            if p.poll() is None:p.send_signal(signal.SIGINT)
            return False,'녹화를 시작하지 못했습니다.'
    def stop(self):
        with self.lock:
            a=self.active()
            if not a:return False,'녹화 중이 아닙니다.'
            os.kill(a['pid'],signal.SIGINT);end=time.monotonic()+20
            while time.monotonic()<end:
                if (self.root/a['name']/'info.json').exists():return True,'녹화를 저장했습니다.'
                time.sleep(.1)
            return False,'저장이 끝나지 않았습니다. 잠시 뒤 목록을 확인하세요.'
    def delete(self,name):
        with self.lock:
            d=self.path(name);a=self.active()
            if (a and a['name']==name) or self.converting()==name:return False,'사용 중인 녹화는 지울 수 없습니다.'
            shutil.rmtree(d);return True,'녹화를 지웠습니다.'
    def convert(self,name):
        with self.lock:
            d=self.path(name)
            if self.active():return False,'녹화 중에는 변환할 수 없어요. 녹화를 먼저 멈추세요.'
            if self.converting():return False,'다른 녹화를 변환하는 중입니다.'
            self.job=(name,self.run(['recording_preview.py',str(d)],nice=True));return True,'영상으로 바꾸는 중입니다.'

bridge=None;recordings=Recordings()
class Handler(BaseHTTPRequestHandler):
    protocol_version='HTTP/1.1'
    def log_message(self,*args):pass
    def send(self,data,mime,status=200):
        self.send_response(status);self.send_header('Content-Type',mime);self.send_header('Content-Length',str(len(data)))
        self.send_header('Cache-Control','no-store');self.send_header('X-Content-Type-Options','nosniff');self.end_headers();self.wfile.write(data)
    def send_recording(self,path):
        """/recordings/<이름>/color.mp4, depth.mp4, lidar.mp4 또는 data.mcap. 영상 탐색을 위해 Range 지원"""
        try:
            _,_,name,kind=path.split('/');d=recordings.path(name);f={**{f'{k}.mp4':d/f'{k}.mp4' for k in ('color','depth','lidar')},'data.mcap':next(iter(sorted(d.glob('*.mcap'))),None)}.get(kind)
            if f is None:raise ValueError
            size=f.stat().st_size
        except (ValueError,OSError):return self.send(b'Not found','text/plain',404)
        m=re.fullmatch(r'bytes=(\d+)-(\d*)',self.headers.get('Range',''));a,b=(int(m[1]),min(int(m[2] or size-1),size-1)) if m else (0,size-1)
        if a>b:return self.send(b'Bad range','text/plain',416)
        self.send_response(206 if m else 200);self.send_header('Content-Type','video/mp4' if kind.endswith('.mp4') else 'application/octet-stream');self.send_header('Content-Length',str(b-a+1));self.send_header('Accept-Ranges','bytes')
        if m:self.send_header('Content-Range',f'bytes {a}-{b}/{size}')
        if kind=='data.mcap':self.send_header('Content-Disposition',f'attachment; filename="{name}.mcap"')
        self.end_headers();left=b-a+1
        with open(f,'rb') as h:
            h.seek(a)
            while left>0 and (x:=h.read(min(262144,left))):self.wfile.write(x);left-=len(x)
    def do_GET(self):
        path=self.path.split('?')[0]
        try:
            if path=='/':return self.send((Path(__file__).parent/'web/index.html').read_bytes(),'text/html; charset=utf-8')
            if path=='/measure':return self.send((Path(__file__).parent/'web/measure.html').read_bytes(),'text/html; charset=utf-8')
            if path=='/api/measure':return self.send(json.dumps(bridge.measure_state()).encode(),'application/json')
            if path=='/api/recordings':return self.send(json.dumps(recordings.items()).encode(),'application/json')
            if path.startswith('/recordings/'):return self.send_recording(path)
            if path=='/api/state':return self.send(json.dumps(bridge.snapshot()).encode(),'application/json')
            if path=='/api/lidar.bin':
                data=bridge.lidar_bin()
                return self.send(data or b'No lidar','application/octet-stream' if data else 'text/plain',200 if data else 503)
            if path=='/snapshot.jpg':
                with bridge.condition:image=bridge.jpeg
                return self.send(image or b'No image','image/jpeg' if image else 'text/plain',200 if image else 503)
            if path=='/stream.mjpg':
                self.connection.settimeout(5)
                self.send_response(200);self.send_header('Content-Type','multipart/x-mixed-replace; boundary=frame')
                self.send_header('Cache-Control','no-store');self.send_header('Connection','close');self.end_headers()
                version=-1
                while rclpy.ok():
                    with bridge.condition:
                        bridge.condition.wait_for(lambda:bridge.version!=version,timeout=1)
                        if bridge.jpeg is None or bridge.version==version:continue
                        image=bridge.jpeg;version=bridge.version
                    self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '+str(len(image)).encode()+b'\r\n\r\n'+image+b'\r\n');self.wfile.flush()
                return
            self.send(b'Not found','text/plain',404)
        except (BrokenPipeError,ConnectionResetError,TimeoutError):pass
    def do_POST(self):
        if self.path not in ('/api/control','/api/manual','/api/power','/api/target','/api/feature','/api/orbit','/api/point','/api/measure','/api/record'):return self.send(b'Not found','text/plain',404)
        origin=self.headers.get('Origin')
        if origin and origin!='http://'+self.headers.get('Host',''):
            return self.send(b'Origin rejected','text/plain',403)
        try:
            size=int(self.headers.get('Content-Length','0'))
            if not 0<size<=256:raise ValueError('Invalid request length')
            data=json.loads(self.rfile.read(size))
            if self.path=='/api/measure':return self.send(json.dumps(bridge.measure(data)).encode(),'application/json')
            if self.path=='/api/target':
                if data.get('action') not in ('approve','dismiss','resume','follow','stop'):raise ValueError('unknown action')
                if data.get('id') is not None and type(data['id']) is not int:raise ValueError('id must be an integer')
                return self.send(json.dumps(bridge.mission_cmd(data['action'],data.get('id'))).encode(),'application/json')
            if self.path=='/api/record':
                a=data.get('action')
                if a=='start':ok,text=recordings.start([k for k in ('color','depth','lidar') if data.get(k) is True])
                elif a=='stop':ok,text=recordings.stop()
                elif a=='delete':ok,text=recordings.delete(data.get('name'))
                elif a=='convert':ok,text=recordings.convert(data.get('name'))
                else:raise ValueError('unknown action')
                return self.send(json.dumps({'success':ok,'message':text}).encode(),'application/json')
            if self.path=='/api/orbit':
                # 원형 비행 설정 (값 검사는 임무 노드가 함)
                return self.send(json.dumps(bridge.mission_cmd('orbit_set',None,orbit={k:data.get(k) for k in ('radius','speed','laps','clockwise')})).encode(),'application/json')
            if self.path=='/api/point':
                # 연습 지점: 차량 없이 이 좌표를 중심으로 원형 비행 (승인은 따로 받음)
                return self.send(json.dumps(bridge.mission_cmd('point',None,point={k:data.get(k) for k in ('lat','lon')})).encode(),'application/json')
            if self.path=='/api/feature':
                if data.get('name') not in ('detect','orbit','follow','pause','aim','center') or type(data.get('on')) is not bool:raise ValueError('unknown feature')
                return self.send(json.dumps(bridge.feature(data['name'],data['on'])).encode(),'application/json')
            if self.path=='/api/power':
                # 전원 끄기: 짐벌 자동 추적을 먼저 멈춘 뒤 systemctl poweroff (sudoers 규칙 필요, 비밀번호 입력 불가)
                if data.get('action')!='poweroff':raise ValueError('action must be poweroff')
                bridge.enable(False);recordings.stop()  # 녹화 중이면 저장부터 마침
                r=subprocess.run(['sudo','-n','/usr/bin/systemctl','poweroff'],capture_output=True,text=True,timeout=10)
                if r.returncode!=0:
                    msg='전원 끄기 권한이 설정되지 않았습니다. sudo bash ~/person_tracking/systemd/install-poweroff.sh 를 한 번 실행하세요.'
                    return self.send(json.dumps({'success':False,'message':msg}).encode(),'application/json',403)
                return self.send(json.dumps({'success':True,'message':'전원을 끄는 중입니다.'}).encode(),'application/json')
            if self.path=='/api/manual':
                # 수동 조정 명령: jog(상대 이동, 축당 최대 10도) / home(기준점 복귀) / set_home(현재 위치를 기준점으로)
                cmd=data.get('cmd')
                if cmd not in ('jog','home','set_home'):raise ValueError('cmd must be jog, home or set_home')
                out={'cmd':cmd}
                if cmd=='jog':
                    for k in ('yaw','pitch'):
                        v=data.get(k,0)
                        if type(v) not in (int,float) or not -10<=v<=10:raise ValueError(f'{k} must be a number in -10..10')
                        out[k]=float(v)
                msg=String();msg.data=json.dumps(out);bridge.manual_pub.publish(msg)
                return self.send(json.dumps({'success':True,'message':'명령을 보냈습니다.'}).encode(),'application/json')
            if type(data.get('enabled')) is not bool:raise ValueError('enabled must be boolean')
            result=bridge.enable(data['enabled']);self.send(json.dumps(result).encode(),'application/json')
        except (ValueError,KeyError) as exc:self.send(json.dumps({'success':False,'message':str(exc)}).encode(),'application/json',400)
        except Exception as exc:self.send(json.dumps({'success':False,'message':str(exc)}).encode(),'application/json',503)

def main():
    global bridge
    threading.Thread(target=cpu_watch,daemon=True).start()
    rclpy.init();bridge=Bridge();thread=threading.Thread(target=rclpy.spin,args=(bridge,),daemon=True);thread.start()
    server=ThreadingHTTPServer(('0.0.0.0',8080),Handler);server.daemon_threads=True
    print('Live camera: http://<RASPBERRY_PI_IP>:8080',flush=True)
    try:server.serve_forever()
    except KeyboardInterrupt:pass
    finally:server.server_close();rclpy.shutdown();thread.join(timeout=2);bridge.destroy_node()
if __name__=='__main__':main()
