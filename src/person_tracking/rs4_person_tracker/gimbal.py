"""DJI CAN framing from CAN-RS4; feedback/CRC validation from ArduPilot driver."""
import struct
import time
import can
from .dji_protocol import calc_crc16, calc_crc32

class Gimbal:
    def __init__(self, channel='can0',duration=.2):
        self.duration=max(1,min(20,round(duration*10)))
        self.bus=can.Bus(interface='socketcan',channel=channel,can_filters=[{'can_id':0x222,'can_mask':0x7FF,'extended':False}])
        self.seq=0

    def exchange(self, cmd, payload):
        while self.bus.recv(timeout=0) is not None:
            pass
        self.seq=(self.seq+1)&0xFFFF
        msg=bytearray(struct.pack('<BHBBBBBHHBB',0xAA,18+len(payload),3,0,0,0,0,self.seq,0,0x0E,cmd))
        struct.pack_into('<H',msg,10,calc_crc16(msg[:10]))
        msg.extend(payload); msg.extend(struct.pack('<I',calc_crc32(msg)))
        for i in range(0,len(msg),8):
            self.bus.send(can.Message(arbitration_id=0x223,is_extended_id=False,data=msg[i:i+8]),timeout=.05)
            time.sleep(.003)
        buf=bytearray(); deadline=time.monotonic()+.25
        while time.monotonic()<deadline:
            frame=self.bus.recv(timeout=.02)
            if frame is None:continue
            if frame.is_error_frame:raise RuntimeError('CAN error frame')
            buf.extend(frame.data)
            while len(buf)>=12:
                size=int.from_bytes(buf[1:3],'little')&0x3FF
                if buf[0]!=0xAA or not 16<=size<=128 or calc_crc16(buf[:10])!=int.from_bytes(buf[10:12],'little'):
                    del buf[0];continue
                if len(buf)<size:break
                reply=bytes(buf[:size]);del buf[:size]
                if calc_crc32(reply[:-4])!=int.from_bytes(reply[-4:],'little'):continue
                if reply[3]&0x20 and reply[8:10]==msg[8:10]:return reply
        raise RuntimeError('Gimbal acknowledgement timeout')

    def attitude(self):
        """자세각 (yaw, pitch, roll) 도: IMU 기준"""
        return self._angles(1)

    def joint(self):
        """관절각 (yaw, pitch, roll) 도: 짐벌 받침(드론) 기준"""
        return self._angles(2)

    def _angles(self,kind):
        r=self.exchange(2,bytes([kind]))
        if len(r)>=26:
            code=r[14]; yaw,roll,pitch=struct.unpack_from('<hhh',r,16)
        elif len(r)>=24:
            code=r[12]; yaw,pitch,roll=struct.unpack_from('<hhh',r,14)
        else:raise RuntimeError('Short attitude reply')
        if code:raise RuntimeError(f'Attitude return code {code}')
        return yaw/10,pitch/10,roll/10

    def position(self,yaw,pitch):
        # Absolute yaw/pitch; bit2 disables roll. Duration is configurable in 0.1s units.
        yaw=(yaw+180)%360-180
        r=self.exchange(0,struct.pack('<hhhBB',round(yaw*10),0,round(pitch*10),0x05,self.duration))
        code=r[14] if len(r)>=19 else r[12]
        if code:raise RuntimeError(f'Position return code {code}')

    def close(self):self.bus.shutdown()
