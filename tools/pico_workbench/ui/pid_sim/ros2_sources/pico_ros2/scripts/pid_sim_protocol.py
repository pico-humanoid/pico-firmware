"""Local PID simulation extension; compatible with existing PICO telemetry/MIT frames."""
import json
import math
import struct
from binascii import crc32

FIELDS = ('target','position','velocity','effort','error','integral','kp','ki','kd','load',
          'p_term','i_term','d_term','inertia','damping')

def frame(kind, payload, sequence=0):
    header=struct.pack('>BHHB',1,sequence % 0x8000,len(payload),kind)
    return header+struct.pack('>I',crc32(header))+payload+struct.pack('>I',crc32(payload))

MODES = {'POSITION':0,'ZERO':1,'DAMPING':2,'MIT':3,'SPEED':4}
ACTIONS = {'DISABLE':0,'ENABLE':1,'MODE':2,'HEARTBEAT':3}

def slot_number(config):
    slot=config['slot']
    if type(slot) is not int or not 0<=slot<32:raise ValueError('slot must be integer 0..31')
    return slot

def config_payload(config):
    slot=slot_number(config)
    values=[float(config[key]) for key in ('kp','ki','kd','load')]+[float(config.get('acceleration',1))]
    for key,v,lo,hi in zip(('kp','ki','kd','load','acceleration'),values,(0,0,0,-1,.1),(100,20,5,1,5)):
        if not math.isfinite(v) or not lo<=v<=hi:raise ValueError(f'{key} must be finite and within {lo}..{hi}')
    payload=struct.pack('>I5f',slot,*values)
    if 'speed_travel' in config:
        travel=config['speed_travel']
        if travel not in ('LIMITED','CONTINUOUS'):raise ValueError('speed_travel must be LIMITED or CONTINUOUS')
        payload+=struct.pack('>I',int(travel=='CONTINUOUS'))
    return payload

def control_payload(config):
    slot=slot_number(config);action=config['action'].upper()
    if action not in ACTIONS:raise ValueError('action must be DISABLE, ENABLE, MODE or HEARTBEAT')
    mode=config.get('mode','POSITION').upper()
    if mode not in MODES:raise ValueError('unknown mode')
    return struct.pack('>III',slot,ACTIONS[action],MODES[mode])

def state_payload(payload):
    if payload[:4] not in (b'PID1',b'PID2',b'PID3'):raise ValueError('not PID state')
    if len(payload)!={b'PID1':84,b'PID2':120,b'PID3':128}[bytes(payload[:4])]:raise ValueError('PID version/size mismatch')
    timestamp,applied,slot=struct.unpack_from('>III',payload,4)
    values=struct.unpack_from('>15f',payload,16)
    if slot>=32 or not all(math.isfinite(v) for v in values):raise ValueError('invalid PID state')
    data=dict(zip(FIELDS,values));steps,dropped=struct.unpack_from('>II',payload,76)
    data.update(firmware=payload[:4].decode(),t_ms=timestamp,applied=applied,slot=slot,
                control_steps=steps,tx_dropped=dropped,source='board_simulated')
    if len(payload)>=120:
        mode,enabled,fault,rejected=struct.unpack_from('>4I',payload,84)
        speed,reference,ff,acc=struct.unpack_from('>4f',payload,100)
        last_reject,=struct.unpack_from('>I',payload,116)
        if mode>4 or enabled>1 or not all(math.isfinite(v) for v in (speed,reference,ff,acc)):raise ValueError('invalid mode state')
        data.update(mode_id=mode,mode=list(MODES)[mode],enabled=bool(enabled),fault_code=fault,
            fault='NONE' if fault==0 else 'HEARTBEAT_TIMEOUT',rejected=rejected,last_reject=last_reject,
            speed_target=speed,speed_reference=reference,tau_ff=ff,acceleration=acc,
            error_unit='rad/s' if mode in (2,4) else 'rad')
    data.update(speed_travel='LIMITED',travel_supported=False,at_limit=False)
    if len(payload)==128:
        continuous,at_limit=struct.unpack_from('>II',payload,120)
        if continuous>1 or at_limit>1:raise ValueError('invalid travel state')
        data.update(speed_travel='CONTINUOUS' if continuous else 'LIMITED',travel_supported=True,at_limit=bool(at_limit))
    return data

class Decoder:
    def __init__(self):
        self.buffer=bytearray();self.bad_crc=0;self.bad_header=0
    def feed(self, data):
        self.buffer.extend(data);out=[]
        while self.buffer:
            if self.buffer[0]!=1:
                del self.buffer[0];continue
            if len(self.buffer)<10:break
            _,sequence,length,kind=struct.unpack_from('>BHHB',self.buffer)
            crc,=struct.unpack_from('>I',self.buffer,6)
            if length>324 or crc!=crc32(self.buffer[:6]):
                self.bad_header+=1;del self.buffer[0];continue
            end=10+length
            if len(self.buffer)<end+4:break
            payload=bytes(self.buffer[10:end]);expected,=struct.unpack_from('>I',self.buffer,end)
            if expected!=crc32(payload):
                self.bad_crc+=1;del self.buffer[0];continue
            out.append((kind,sequence,payload));del self.buffer[:end+4]
        return out
