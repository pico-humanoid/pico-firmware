"""Robot14 protocol peer. Echoes targets without modelling mechanics."""
import struct
import time
from bridge import m, group_ids


class Mock:
    def __init__(self, mask=0x3fff):
        self.ids = group_ids(mask)
        self.mask = m.member_mask(self.ids)
        self.rx = bytearray()
        self.mode = 1
        self.kd = 600
        self.targets = {}
        self.drives = {}
        self.next = 0
        self.online = False
        self.rejected = False
        self.busoff = False

    def send(self, kind, payload, seq=0):
        self.rx.extend(m.packet(kind, seq, 123, payload))

    def write(self, wire):
        kind, seq, token, data = m.Parser().feed(wire)[0]
        if kind == m.HELLO:
            self.online = True
            self.send(m.INFO,m.INFO_DATA.pack(token,bytes(12),160000000,m.SIGNATURE,100,200))
        elif kind == m.STOP:
            self.mode = 4
            self.targets.clear()
        else:
            assert token == 123
            if kind in (m.MODE,m.ENABLE,m.SET_KD):
                self.send(m.ACK,bytes([kind,int(self.rejected),data[0] if kind!=m.SET_KD else 0]) + (data[2:] if kind==m.ENABLE and not self.rejected else b""),seq)
                if not self.rejected:
                    if kind == m.MODE:
                        self.mode = data[0]
                        self.targets.clear()
                    elif kind == m.ENABLE:
                        self.mode = 3
                        self.targets[data[0]] = m.ZERO
                        self.drives[data[0]] = data[1] if len(data)>1 else 0
                    else:
                        self.kd, = struct.unpack('<H',data)
            elif kind == m.DRIVE_SET:
                i,drive,x = struct.unpack('<BBh',data)
                assert i in self.targets and drive == self.drives[i]
                self.targets[i] = (x,0,0,0,0) if drive==5 else (0,x,0,0,0)
            elif kind == m.SET:
                mask, = struct.unpack_from('<H',data)
                assert mask == m.member_mask(self.targets)
                for j,i in enumerate(sorted(self.targets)):
                    self.targets[i] = struct.unpack_from('<5h',data,2+10*j)
            elif kind == m.DISABLE:
                self.send(m.ACK,bytes([kind,0,data[0]]),seq)
                self.targets.pop(data[0],None)
            else:
                assert kind in (m.PING,m.KEEP_DAMPING,m.SELECT)
        return len(wire)

    def read(self, size):
        now = time.monotonic()
        if self.online and now >= self.next:
            self.next = now+.02
            stamp = int(now*1000)&0xffffffff
            fields = [0]*22
            fields[14] = int(self.busoff)
            self.send(m.STATE,m.STATE_DATA.pack(stamp,self.mode==4,0,*fields))
            self.send(m.FSM,m.FSM_DATA.pack(self.mode,self.mode,0,self.mode==4,self.mask,self.mask,self.mode==1))
            self.send(m.KD_REPORT,struct.pack('<H',self.kd))
            for i in self.ids:
                active = i in self.targets or self.mode == 2
                self.send(m.NODE,m.NODE_DATA.pack(i,m.topology(i)[0],m.topology(i)[1]=="RS10P",11 if active else 0,
                          15 if active else 7,0,0,128|(self.drives.get(i,0) if active else 0),0,0,0,250,
                          *self.targets.get(i,m.ZERO),0,500 if active else 0,0,0,500 if active else 0),stamp)
        result = bytes(self.rx[:size])
        del self.rx[:size]
        return result

    def close(self):
        pass
