"""Best-effort outbound MAVLink display; NOT a MAVLink autopilot or control endpoint.
No parameters, mission upload, arming, joystick, or commands are implemented.
"""
import math
import socket
import time

class Display:
    def __init__(self):
        try:
            from pymavlink.dialects.v20 import common as dialect
        except ImportError as e:
            raise RuntimeError('Optional display requires pymavlink; base lab needs no pip packages') from e
        self.d=dialect
        self.sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
        self.sock.bind(('127.0.0.1',0));self.sock.setblocking(False)
        self.target=('127.0.0.1',14550)
        self.mav=dialect.MAVLink(self,srcSystem=240,srcComponent=1)
        self.last_heartbeat=-100
        self.note_sent=False
    def write(self,data):
        try:self.sock.sendto(data,self.target)
        except OSError:pass
    def send(self,s):
        # Empty the return socket WITHOUT interpreting any packet.
        for _ in range(32):
            try:self.sock.recvfrom(4096)
            except BlockingIOError:break
        d=self.d;m=self.mav
        ms=int(s.t*1000)&0xffffffff
        base=d.MAV_MODE_FLAG_SAFETY_ARMED if s.armed else 0
        if s.t-self.last_heartbeat>=1:
            m.heartbeat_send(d.MAV_TYPE_QUADROTOR,d.MAV_AUTOPILOT_INVALID,base,0,d.MAV_STATE_ACTIVE)
            self.last_heartbeat=s.t
            m.statustext_send(d.MAV_SEVERITY_NOTICE,b'SIMULATION ONLY / DISPLAY ONLY / NO CONTROL')
        m.attitude_send(ms,*s.att,*s.gyro)
        sn=s.last_sensors;g=sn['gnss']
        if g['ok']:
            lat,lon=int(g['lat']*1e7),int(g['lon']*1e7)
            m.global_position_int_send(ms,lat,lon,int(g['alt_m']*1000),int(g['alt_m']*1000),
                int(s.vel[1]*100),int(s.vel[0]*100),int(-s.vel[2]*100),65535)
            m.gps_raw_int_send(int(s.t*1e6),3,lat,lon,int(g['alt_m']*1000),100,65535,
                min(65534,int(math.hypot(*s.vel[:2])*100)),65535,g['satellites'])
        else:
            m.gps_raw_int_send(int(s.t*1e6),0,0,0,0,65535,65535,0,65535,0)
        m.sys_status_send(0,0,0,0,min(65534,int(s.voltage*1000)),min(32767,int(s.current*100)),
                          int(s.soc*100),0,0,0,0,0,0)
        m.vfr_hud_send(math.hypot(*s.vel[:2]),math.hypot(*s.vel[:2]),0,50 if s.armed else 0,s.pos[2],s.vel[2])
    def close(self):self.sock.close()
