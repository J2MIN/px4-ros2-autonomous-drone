import json
import math
import threading
import time
from pathlib import Path
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo, CompressedImage
from std_msgs.msg import String
from std_srvs.srv import SetBool
from ultralytics import YOLO
from .control import Servo
from .gimbal import Gimbal

ROOT=Path(__file__).resolve().parents[1]

class PersonTracker(Node):
    def __init__(self):
        super().__init__('person_tracker')
        defaults={'model':str(ROOT/'models/yolov8n_ncnn_model'), 'image_topic':'/camera/camera/color/image_raw',
                  'camera_info_topic':'/camera/camera/color/camera_info','confidence':0.45,'imgsz':320,
                  # 추적 대상 COCO 클래스: 2 승용차, 3 오토바이, 5 버스, 7 트럭 (사람만 추적하려면 [0])
                  'target_classes':[2,3,5,7],
                  'enable_gimbal':False,
                  # 짐벌 제어 경로: can = RS4를 CAN으로 직접 / mavlink = mavlink_bridge.py를 거쳐 PX4 짐벌 매니저로
                  'gimbal_backend':'can','gimbal_pose_hz':0.0,'image_rotate_180':False,'enable_buzzer':True,'buzzer_line':'GPIO27','buzzer_mode':'active-high','buzzer_rearm_s':3.0,'can_interface':'can0','yaw_sign':1.0,'pitch_sign':-1.0,
                  'max_frame_age':0.6,'target_lost_timeout':2.0,'control_hz':20.0,'max_step_deg':12.0,'gain':2.8,'deadband':0.035,
                  'yaw_span_deg':30.0,'pitch_limit':False,'pitch_span_deg':25.0,'move_duration':0.2,'resume_band':0.06,'max_speed':60.0,'acceleration':160.0,'filter_tau':0.05}
        for k,v in defaults.items():self.declare_parameter(k,v)
        self.param=lambda k:self.get_parameter(k).value
        self.lock=threading.Lock();self.latest=None;self.serial=0;self.result=None
        self.fx_ratio=.8;self.fy_ratio=1.1
        self.stop_event=threading.Event();self.target_id=None;self.last_target=0.;self.hits=0
        self.gimbal=None;self.servo=None;self.fault=None;self.enabled=False;self.motion_active=False;self.control_target_id=None
        # 기준점(home): 자동 추적·수동 조정 공통 이동 범위의 중심. pose: 최근 측정 자세
        self.home=None;self.pose=None;self.pose_time=0.;self.manual_note=None
        # 부저: 추적 대상(차량)이 3프레임 연속 보이면 1회 알림, buzzer_rearm_s 동안 안 보이면 다시 준비
        self.buzzer=None;self.buzz_lock=threading.Lock();self.buzz_armed=True;self.person_frames=0;self.last_person=0.
        if self.param('enable_buzzer'):
            try:
                import sys as _sys;_sys.path.insert(0,str(ROOT))
                from buzzer import Buzzer
                self.buzzer=Buzzer(self.param('buzzer_line'),self.param('buzzer_mode'))
            except Exception as exc:
                self.get_logger().warning(f'부저를 쓸 수 없습니다: {exc}')
        self.pub=self.create_publisher(String,'/person_tracker/tracks',10)
        self.image_pub=self.create_publisher(CompressedImage,'/person_tracker/annotated/compressed',1)
        self.control_pub=self.create_publisher(String,'/person_tracker/gimbal_status',10)
        self.create_subscription(Image,self.param('image_topic'),self.image_cb,qos_profile_sensor_data)
        self.create_subscription(CameraInfo,self.param('camera_info_topic'),self.info_cb,qos_profile_sensor_data)
        self.create_service(SetBool,'/person_tracker/enable_gimbal',self.enable_cb)
        self.create_subscription(String,'/person_tracker/manual_cmd',self.manual_cb,10)
        self.create_timer(1./self.param('control_hz'),self.control)
        # 차량 좌표 계산용 짐벌 각도 발행 (gimbal_pose_hz>0일 때만, CAN 직접 연결 전용)
        self.gimbal_pose_pub=self.create_publisher(String,'/person_tracker/gimbal_pose',10)
        if self.param('gimbal_pose_hz')>0:self.create_timer(1./self.param('gimbal_pose_hz'),self.publish_gimbal_pose)
        self.model=YOLO(self.param('model'),task='detect')
        self.classes=[int(c) for c in self.param('target_classes')]
        self.get_logger().info('Warming up YOLOv8n (classes: '+', '.join(self.model.names[c] for c in self.classes)+')')
        self.model.predict(np.zeros((320,320,3),np.uint8),imgsz=self.param('imgsz'),verbose=False,device='cpu')
        if self.param('enable_gimbal'):self.set_enabled(True)
        self.worker=threading.Thread(target=self.infer,daemon=True);self.worker.start()
        self.get_logger().info(f'Ready: {self.param("image_topic")}, gimbal={self.enabled}')

    def info_cb(self,msg):
        if msg.k[0]>0 and msg.k[4]>0:
            self.fx_ratio=msg.k[0]/msg.width;self.fy_ratio=msg.k[4]/msg.height

    def image_cb(self,msg):
        with self.lock:
            self.serial+=1;self.latest=(msg,time.monotonic(),self.serial)

    def frame_age(self,msg,received):
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        ros_age=self.get_clock().now().nanoseconds*1e-9-stamp
        if ros_age < -.1:return float('inf')
        return max(time.monotonic()-received,ros_age)

    def make_gimbal(self):
        # gimbal_backend 파라미터에 따라 CAN 직접 제어 또는 MAVLink 브리지 어댑터 (인터페이스 동일)
        backend=self.param('gimbal_backend')
        if backend=='mavlink':
            from .bridge_gimbal import BridgeGimbal
            return BridgeGimbal()
        if backend!='can':raise ValueError(f'알 수 없는 gimbal_backend: {backend}')
        return Gimbal(self.param('can_interface'),self.param('move_duration'))

    def set_enabled(self,enabled):
        if self.gimbal is not None and self.motion_active:
            yaw,pitch,_=self.gimbal.attitude()
            self.gimbal.position(yaw,pitch)
        self.motion_active=False
        self.enabled=False
        # MAVLink 경로: 자동 추적을 끄면 PX4 짐벌 제어권 반납 (QGC·조종기가 다시 제어 가능)
        if not enabled and hasattr(self.gimbal,'set_control'):self.gimbal.set_control(False)
        if enabled:
            if self.gimbal is None:self.gimbal=self.make_gimbal()
            yaw,pitch,_=self.gimbal.attitude()
            if self.param('pitch_limit') and not -25<=pitch<=45:raise RuntimeError('Initial pitch outside configured envelope')
            # 기준점이 없거나 현재 자세가 기준점 범위 밖이면 현재 자세를 새 기준점으로
            if self.home is None or not self.within_home(yaw,pitch):self.home=(yaw,pitch)
            self.servo=Servo(self.home[0],self.home[1],self.param('yaw_sign'),self.param('pitch_sign'),
                             gain=self.param('gain'),deadband=self.param('deadband'),max_step=self.param('max_step_deg'),
                             yaw_span=self.param('yaw_span_deg'),pitch_span=self.param('pitch_span_deg'),
                             resume_band=self.param('resume_band'),max_speed=self.param('max_speed'),
                             acceleration=self.param('acceleration'),filter_tau=self.param('filter_tau'),
                             horizon=self.param('move_duration'),pitch_lo=self.home_limits()[2],pitch_hi=self.home_limits()[3])
            self.fault=None;self.enabled=True
        self.get_logger().info(f'Gimbal enabled={self.enabled}')

    def person_alert(self,tracks,now):
        if self.buzzer is None:return
        if any(t['id'] is not None for t in tracks):
            self.person_frames+=1;self.last_person=now
            if self.buzz_armed and self.person_frames>=3:
                self.buzz_armed=False
                self.get_logger().info('차량 발견 -> 부저')
                threading.Thread(target=self._buzz,daemon=True).start()
        else:
            self.person_frames=0
            if not self.buzz_armed and now-self.last_person>self.param('buzzer_rearm_s'):self.buzz_armed=True

    def _buzz(self):
        if not self.buzz_lock.acquire(blocking=False):return
        try:self.buzzer.alert()
        except Exception as exc:self.get_logger().warning(f'부저 오류: {exc}')
        finally:self.buzz_lock.release()

    def home_limits(self):
        hy,hp=self.home;ys=self.param('yaw_span_deg');ps=self.param('pitch_span_deg')
        # pitch_limit=False면 pitch는 제한 없음 (yaw만 기준점 ±yaw_span)
        if not self.param('pitch_limit'):return hy-ys,hy+ys,-math.inf,math.inf
        return hy-ys,hy+ys,max(-25.,hp-ps),min(45.,hp+ps)

    def wrap_yaw(self,yaw):
        # 기준점 기준 ±180도로 정규화 (짐벌 yaw는 -180~180으로 감김)
        return self.home[0]+(yaw-self.home[0]+180)%360-180

    def within_home(self,yaw,pitch):
        y0,y1,p0,p1=self.home_limits();yaw=self.wrap_yaw(yaw)
        return y0-.5<=yaw<=y1+.5 and p0-.5<=pitch<=p1+.5

    def note(self,text):self.manual_note={'text':text,'time':time.time()}

    def set_pose(self,yaw,pitch):self.pose=(yaw,pitch);self.pose_time=time.monotonic()

    def manual_cb(self,msg):
        # 웹 UI 수동 조정: 자동 추적이 꺼져 있을 때만, 기준점 범위 안에서만 이동 (약 30도/초)
        try:
            cmd=json.loads(msg.data);kind=cmd.get('cmd')
            if kind not in ('jog','home','set_home','nudge'):raise ValueError(f'알 수 없는 명령: {kind}')
            if self.enabled:raise RuntimeError('자동 추적 중에는 수동 조정을 할 수 없습니다.')
            if self.gimbal is None:self.gimbal=self.make_gimbal()
            yaw,pitch,_=self.gimbal.attitude();self.set_pose(yaw,pitch)
            if kind=='nudge':
                # 비행 중 자동 조정: 기준점과 상관없이 지금 자세에서 조금 이동. 좌우는 드론 기준 ±30도 안에서만
                dy=float(cmd.get('yaw',0));dp=float(cmd.get('pitch',0))
                if not (math.isfinite(dy) and math.isfinite(dp)) or abs(dy)>10 or abs(dp)>10:raise ValueError('한 번에 최대 10도까지 이동합니다.')
                if dy:
                    joint=self.gimbal.joint()[0]
                    if abs(joint+dy)>30 and abs(joint+dy)>abs(joint):dy=0.
                old=self.gimbal.duration
                self.gimbal.duration=max(2,min(20,math.ceil(max(abs(dy),abs(dp))/30*10)))
                try:self.gimbal.position(yaw+dy,pitch+dp)
                finally:self.gimbal.duration=old
                self.pose_time=0.;self.note(f'자동 조정: 좌우 {dy:+.1f}도, 위아래 {dp:+.1f}도');return
            if kind=='set_home' or self.home is None:
                if self.param('pitch_limit') and not -25<=pitch<=45:raise RuntimeError('pitch가 -25~45도 밖이라 기준점으로 쓸 수 없습니다.')
                self.home=(yaw,pitch)
                if kind=='set_home':self.note('현재 자세를 기준점으로 설정했습니다.');return
            yaw=self.wrap_yaw(yaw)
            if kind=='jog':
                dy=float(cmd.get('yaw',0));dp=float(cmd.get('pitch',0))
                if not (math.isfinite(dy) and math.isfinite(dp)) or abs(dy)>10 or abs(dp)>10:raise ValueError('한 번에 최대 10도까지 이동합니다.')
                ty,tp=yaw+dy,pitch+dp
            else:ty,tp=self.home
            y0,y1,p0,p1=self.home_limits()
            cy,cp=max(y0,min(y1,ty)),max(p0,min(p1,tp))
            clipped=abs(cy-ty)>.05 or abs(cp-tp)>.05
            dist=max(abs(cy-yaw),abs(cp-pitch))
            if dist<.05:self.note('범위 한계라 더 이동하지 않습니다.' if clipped else '이미 그 위치입니다.');return
            old=self.gimbal.duration
            self.gimbal.duration=max(2,min(20,math.ceil(dist/30*10)))
            try:self.gimbal.position(cy,cp)
            finally:self.gimbal.duration=old
            self.pose_time=0.
            self.note('범위 한계에서 멈췄습니다.' if clipped else f'이동 중: yaw {cy-self.home[0]:+.1f}도, pitch {cp:.1f}도')
        except Exception as exc:
            self.note(f'수동 조정 실패: {exc}')

    def publish_gimbal_pose(self):
        try:
            if self.gimbal is None:self.gimbal=self.make_gimbal()
            if not hasattr(self.gimbal,'joint'):return
            t0=time.time();joint=self.gimbal.joint();t1=time.time();att=self.gimbal.attitude();t2=time.time()
        except Exception as exc:
            self.get_logger().warning(f'짐벌 각도 읽기 실패: {exc}',throttle_duration_sec=5.0);return
        # yaw = 드론 기준 관절각, pitch·roll = 중력 기준 자세각
        out=String();out.data=json.dumps({'t':(t0+t2)/2,'yaw':joint[0],'pitch':att[1],'roll':att[2]});self.gimbal_pose_pub.publish(out)

    def enable_cb(self,request,response):
        try:self.set_enabled(request.data);response.success=True;response.message=f'enabled={self.enabled}'
        except Exception as exc:response.success=False;response.message=str(exc);self.fault=str(exc)
        return response

    def infer(self):
        processed=-1
        while not self.stop_event.is_set():
            with self.lock:item=self.latest
            if item is None or item[2]==processed:
                self.stop_event.wait(.01);continue
            msg,received,processed=item
            if self.frame_age(msg,received)>self.param('max_frame_age'):continue
            try:
                if msg.encoding not in ('rgb8','bgr8'):raise ValueError(f'Unsupported encoding {msg.encoding}')
                raw=np.frombuffer(msg.data,np.uint8).reshape(msg.height,msg.step)
                image=raw[:,:msg.width*3].reshape(msg.height,msg.width,3)
                if msg.encoding=='rgb8':image=cv2.cvtColor(image,cv2.COLOR_RGB2BGR)
                else:image=image.copy()
                # 카메라를 거꾸로 장착한 경우 영상을 180도 회전 (검출·오차·웹 화면 모두 회전된 영상 기준)
                if self.param('image_rotate_180'):image=cv2.rotate(image,cv2.ROTATE_180)
                started=time.monotonic()
                result=self.model.track(image,persist=True,tracker='bytetrack.yaml',classes=self.classes,conf=self.param('confidence'),
                                        imgsz=self.param('imgsz'),device='cpu',verbose=False)[0]
                tracks=[]
                if result.boxes is not None:
                    boxes=result.boxes
                    for i,coords in enumerate(boxes.xyxy.cpu().tolist()):
                        ident=int(boxes.id[i].item()) if boxes.id is not None else None
                        x1,y1,x2,y2=coords
                        tracks.append({'id':ident,'label':self.model.names[int(boxes.cls[i])],'confidence':round(float(boxes.conf[i]),3),'bbox':coords,
                                       'cx':(x1+x2)/2,'cy':(y1+y2)/2})
                now=time.monotonic()
                self.person_alert(tracks,now)
                target=next((t for t in tracks if t['id'] is not None and t['id']==self.target_id),None)
                if target is None:
                    self.hits=0
                    if self.target_id is None or now-self.last_target>self.param('target_lost_timeout'):
                        candidates=[t for t in tracks if t['id'] is not None]
                        target=max(candidates,key=lambda t:(t['bbox'][2]-t['bbox'][0])*(t['bbox'][3]-t['bbox'][1]),default=None)
                        self.target_id=target['id'] if target else None
                if target is not None:
                    self.last_target=now;self.hits+=1
                    ex=(target['cx']-msg.width/2)/(msg.width/2)
                    ey=(target['cy']-msg.height/2)/(msg.height/2)
                else:ex=ey=0.
                age=self.frame_age(msg,received)
                data={'tracks':tracks,'target_id':self.target_id,'target_visible':target is not None,
                      'confirmed':self.hits>=3,'error_x':ex,'error_y':ey,'inference_ms':round((now-started)*1000,1),
                      'frame_age_ms':round(age*1000,1),'gimbal_enabled':self.enabled,'fault':self.fault,
                      # 좌표 계산용: 영상 촬영 시각과 회전 여부
                      'stamp':msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9,'rotated':bool(self.param('image_rotate_180'))}
                with self.lock:self.result=(data,msg,received)
                out=String();out.data=json.dumps(data,allow_nan=False);self.pub.publish(out)
                if self.image_pub.get_subscription_count()>0:
                    for t in tracks:
                        x1,y1,x2,y2=map(int,t['bbox']); color=(0,255,0) if t['id']==self.target_id else (255,150,0)
                        cv2.rectangle(image,(x1,y1),(x2,y2),color,2)
                        cv2.putText(image,f"{t['label']} #{t['id']} {t['confidence']:.2f}",(x1,max(15,y1-5)),cv2.FONT_HERSHEY_SIMPLEX,.5,color,1)
                    cv2.drawMarker(image,(msg.width//2,msg.height//2),(0,0,255),cv2.MARKER_CROSS,15,1)
                    ok,encoded=cv2.imencode('.jpg',image,[cv2.IMWRITE_JPEG_QUALITY,75])
                    if ok:
                        out_image=CompressedImage();out_image.header=msg.header;out_image.format='jpeg';out_image.data=encoded.tobytes()
                        self.image_pub.publish(out_image)
            except Exception as exc:
                with self.lock:self.result=None
                self.get_logger().error(f'Inference error: {exc}')
                self.stop_event.wait(.5)

    def control(self):
        status={'enabled':self.enabled,'fault':self.fault,'state':'disabled'}
        # 자동 추적이 꺼져 있으면 약 3Hz로 자세를 읽어 수동 조정 화면에 표시
        if not self.enabled and self.gimbal is not None and time.monotonic()-self.pose_time>.3:
            try:y,p,_=self.gimbal.attitude();self.set_pose(y,p)
            except Exception as exc:self.note(f'자세 읽기 실패: {exc}');self.pose_time=time.monotonic()
        # 웹 UI 각도 범위 바용: 기준점 기준 허용 범위 (control.py 제한과 동일)
        if self.home is not None:
            y0,y1,p0,p1=self.home_limits()
            status['limits']={'yaw_origin':self.home[0],'yaw_min':y0,'yaw_max':y1,
                              'pitch_origin':self.home[1],'pitch_min':p0 if math.isfinite(p0) else None,
                              'pitch_max':p1 if math.isfinite(p1) else None}
        if not self.enabled and self.pose is not None:
            status.update({'yaw':self.wrap_yaw(self.pose[0]) if self.home else self.pose[0],'pitch':self.pose[1]})
        if self.manual_note:status['manual_note']=self.manual_note
        with self.lock:item=self.result
        try:
            if self.enabled:
                status['state']='waiting_for_person'
                if item:
                    data,msg,received=item
                    age=self.frame_age(msg,received)
                    status['frame_age_ms']=round(age*1000,1)
                    if age>self.param('max_frame_age'):status['state']='stale_frame'
                    elif data['target_visible'] and data['confirmed']:
                        yaw,pitch,roll=self.gimbal.attitude()
                        yaw=self.servo.yaw_origin+(yaw-self.servo.yaw_origin+180)%360-180
                        if not self.within_home(yaw,pitch):
                            raise RuntimeError('Gimbal outside startup movement envelope')
                        if self.control_target_id!=data['target_id']:
                            self.servo.reset();self.control_target_id=data['target_id']
                        y,p=self.servo.target(yaw,pitch,data['error_x'],data['error_y'],self.fx_ratio,self.fy_ratio)
                        status.update({'state':'centered','yaw':yaw,'pitch':pitch,'roll':roll,'target_id':data['target_id'],
                                       'yaw_speed':round(self.servo._velocity[0],2),'pitch_speed':round(self.servo._velocity[1],2)})
                        if abs(y-yaw)>=.1 or abs(p-pitch)>=.1:
                            # Recheck age after CAN feedback before commanding movement.
                            if self.frame_age(msg,received)<=self.param('max_frame_age'):
                                self.gimbal.position(y,p);self.motion_active=True;status.update({'state':'moving','target_yaw':y,'target_pitch':p})
                            else:status['state']='stale_frame'
                        elif self.motion_active:
                            self.gimbal.position(yaw,pitch);self.motion_active=False
            if self.enabled and status['state'] in ('waiting_for_person','stale_frame'):
                self.servo.reset()
                if self.motion_active:
                    yaw,pitch,_=self.gimbal.attitude()
                    self.gimbal.position(yaw,pitch);self.motion_active=False
        except Exception as exc:
            self.enabled=False;self.motion_active=False;self.fault=str(exc)
            status.update({'enabled':False,'fault':self.fault,'state':'fault'})
            self.get_logger().error(f'Gimbal stopped: {exc}')
        out=String();out.data=json.dumps(status);self.control_pub.publish(out)

    def close(self):
        try:self.set_enabled(False)
        except Exception:pass
        self.enabled=False;self.stop_event.set();self.worker.join(timeout=5)
        if self.gimbal:self.gimbal.close()
        if self.buzzer:
            try:self.buzzer.release()
            except Exception:pass
        self.destroy_node()

def main():
    rclpy.init();node=None
    try:
        node=PersonTracker();rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        if node:node.close()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()
