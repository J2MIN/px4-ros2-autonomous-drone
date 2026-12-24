"""짐벌 자세각·관절각 비교. 기본은 읽기만, --move면 yaw ±20, pitch -30도 이동 후 원위치
사용: .venv/bin/python tools/gimbal_angles.py [--move] [--watch 초]"""
import sys,time,math,os
sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from rs4_person_tracker.gimbal import Gimbal
g=Gimbal('can0',1.5); g.seq=30000  # 추적기의 요청 번호와 겹치지 않게
def read(f):
    for _ in range(5):
        try: return f()
        except RuntimeError as e: err=e; time.sleep(.05)
    raise err
def show(t):
    a=read(g.attitude); j=read(g.joint); print(f'{t:14s} 자세 yaw {a[0]:7.1f} pitch {a[1]:6.1f} roll {a[2]:5.1f} | 관절 yaw {j[0]:7.1f} pitch {j[1]:6.1f} roll {j[2]:5.1f}',flush=True); return a,j
print('관절각 원본:',read(lambda:g.exchange(2,b'\x02')).hex(' '))
a0,_=show('시작')
if '--move' in sys.argv:
    try:
        for dy,dp in ((20,0),(-20,0),(0,-15),(0,-30),(20,-30)):
            y,p=a0[0]+dy,a0[1]+dp
            for _ in range(3):
                try: g.position(y,p); break
                except RuntimeError as e: print('재시도',e)
            time.sleep(3); show(f'yaw{dy:+d} pit{dp:+d}')
    finally:
        for _ in range(5):
            try: g.position(a0[0],a0[1]); break
            except RuntimeError: time.sleep(.1)
        time.sleep(3); show('원위치')
if '--watch' in sys.argv:
    end=time.time()+float(sys.argv[sys.argv.index('--watch')+1])
    while time.time()<end: show(time.strftime('%H:%M:%S')); time.sleep(1)
g.close()
