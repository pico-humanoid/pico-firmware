"""Serial owner for the board PID simulation. No plant or PID is run on the host."""
import json
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from serial import Serial
from sensor_msgs.msg import JointState
from std_msgs.msg import String, UInt32MultiArray
from pico_interfaces.msg import MitCommands
from pico_py.mcu.payload import decode_payload, encode_mit_payload, MitCommand
from .pid_sim_protocol import Decoder, config_payload, frame, state_payload, control_payload
from .mcu_driver import _battery_state, _joy
from sensor_msgs.msg import BatteryState, Joy

class PidSimBridge(Node):
    def __init__(self):
        super().__init__('pid_sim_bridge')
        self.declare_parameter('port','/dev/ttyACM0')
        self.declare_parameter('baudrate',115200)
        self.port=self.get_parameter('port').value
        self.serial=Serial(self.port,self.get_parameter('baudrate').value,timeout=0,write_timeout=0.1,exclusive=True)
        self.decoder=Decoder();self.sequence=0;self.last_rx=time.monotonic();self.start=time.monotonic()
        self.modes={};self.travel_supported=False;self.ready=False;self.last_state_log=0;self.last_battery=0
        self.joints=self.create_publisher(JointState,'/joint_states',qos_profile_sensor_data)
        self.states=self.create_publisher(String,'/pid_sim/state',qos_profile_sensor_data)
        self.battery=self.create_publisher(BatteryState,'/battery_state',qos_profile_sensor_data)
        self.joy=self.create_publisher(Joy,'/joy',qos_profile_sensor_data)
        self.create_subscription(MitCommands,'/mit_commands',self.command,qos_profile_sensor_data)
        self.create_subscription(String,'/pid_sim/config',self.configure,10)
        self.create_subscription(String,'/pid_sim/control',self.control,10)
        self.create_subscription(UInt32MultiArray,'/pid_sim/heartbeat',self.heartbeat,10)
        self.create_timer(0.005,self.receive)
        self.get_logger().info(f'USB connected: {self.port},115200. Waiting for board PID2/PID3 identity; feedback is SIMULATED.')
    def send(self,kind,payload):
        data=frame(kind,payload,self.sequence);self.sequence+=1
        if self.serial.write(data)!=len(data):raise OSError('incomplete serial write')
    def command(self,msg):
        if not self.ready:
            self.get_logger().warning('Command rejected: no fresh board identity. Flash PID firmware first.');return
        try:
            values={}
            for c in msg.commands:
                if c.motor_id in values:raise ValueError('duplicate motor slot')
                if not c.valid:continue
                mode=self.modes.get(c.motor_id)
                if mode=='POSITION' and (c.dq_r!=0 or c.tau_ff!=0):raise ValueError('POSITION requires dq_r=tau_ff=0')
                if mode=='SPEED' and c.tau_ff!=0:raise ValueError('SPEED requires tau_ff=0')
                if not 0<=c.k_p<=100:raise ValueError('PID bench kp range is 0..100')
                values[c.motor_id]=MitCommand(k_p=c.k_p,k_d=c.k_d,q_r=c.q_r,dq_r=c.dq_r,tau_ff=c.tau_ff,valid=True)
            if values:
                self.send(2,encode_mit_payload(values))
                self.get_logger().info('MIT submitted: '+', '.join(f'slot{k} q={v.q_r:+.3f} v={v.dq_r:+.3f} ff={v.tau_ff:+.3f} kp={v.k_p:g} kd={v.k_d:g}' for k,v in values.items()))
        except (ValueError,TypeError,OverflowError) as e:self.get_logger().warning(f'Command rejected: {e}')
    def configure(self,msg):
        if not self.ready:
            self.get_logger().warning('Configuration rejected: no board identity.');return
        try:
            config=json.loads(msg.data)
            if 'speed_travel' in config and not self.travel_supported:raise ValueError('Travel selection requires PID3 firmware; flash the new image')
            self.send(0x31,config_payload(config))
            self.get_logger().info('PID configuration submitted: '+msg.data)
        except (ValueError,KeyError,TypeError,OverflowError) as e:self.get_logger().warning(f'Configuration rejected: {e}')
    def control(self,msg):
        if not self.ready:self.get_logger().warning('Control rejected: board not ready');return
        try:
            control=json.loads(msg.data);self.send(0x32,control_payload(control))
            if control['action'].upper()!='HEARTBEAT':self.get_logger().info('Mode control submitted: '+msg.data)
        except (ValueError,KeyError,TypeError,AttributeError) as error:self.get_logger().warning(f'Control rejected: {error}')
    def heartbeat(self,msg):
        if not self.ready:return
        if len(msg.data)>32:self.get_logger().warning('Too many heartbeat slots');return
        for slot in set(msg.data):
            try:self.send(0x32,control_payload(dict(slot=int(slot),action='HEARTBEAT')))
            except ValueError as error:self.get_logger().warning(str(error))
    def receive(self):
        chunk=self.serial.read(min(self.serial.in_waiting,4096))
        for kind,_,payload in self.decoder.feed(chunk):
            stamp=self.get_clock().now().to_msg()
            if kind==1:
                try:data=decode_payload(payload)
                except ValueError as e:self.get_logger().warning(f'Telemetry rejected: {e}');continue
                message=JointState();message.header.stamp=stamp
                for i,m in enumerate(data.motor):
                    if m.valid:
                        message.name.append(f'sim_joint_{i:02d}');message.position.append(m.position)
                        message.velocity.append(m.speed);message.effort.append(m.torque)
                self.joints.publish(message)
                now=time.monotonic()
                if now-self.last_battery>=1:
                    for build,pub in ((_battery_state,self.battery),(_joy,self.joy)):
                        m=build(data)
                        if m is not None:m.header.stamp=stamp;pub.publish(m)
                    self.last_battery=now
            elif kind==0x30:
                try:state=state_payload(payload)
                except ValueError as e:self.get_logger().warning(str(e));continue
                if state['firmware'] not in ('PID2','PID3'):raise RuntimeError('Old PID1 firmware: flash the new PID2 image first.')
                self.travel_supported=state['travel_supported']
                self.modes[state['slot']]=state['mode']
                self.last_rx=time.monotonic()
                if not self.ready:
                    self.ready=True;self.get_logger().info(f"Ready: board {state['firmware']} verified; 200 Hz control / 20 Hz telemetry / simulated motor.")
                state['crc_errors']=self.decoder.bad_crc
                state['header_resyncs']=self.decoder.bad_header
                self.states.publish(String(data=json.dumps(state)))
                if self.last_rx-self.last_state_log>=1:
                    self.last_state_log=self.last_rx
                    self.get_logger().info(f"BOARD slot={state['slot']} mode={state['mode']} enabled={state['enabled']} fault={state['fault']} applied={state['applied']} target={state['target']:+.3f} q={state['position']:+.3f} error={state['error']:+.3f} v={state['velocity']:+.3f} torque={state['effort']:+.3f}")
        if time.monotonic()-self.last_rx>5:
            raise RuntimeError('No board PID state for 5 seconds. Check USB and flash the current McuSim image.')
    def destroy_node(self):
        if hasattr(self,'serial'):self.serial.close()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args);node=None
    try:
        node=PidSimBridge();rclpy.spin(node)
    except KeyboardInterrupt:pass
    except Exception as e:
        if node:node.get_logger().error(str(e))
        else:print(f'PID bridge startup failed: {e}',flush=True)
        raise SystemExit(1)
    finally:
        if node:node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
