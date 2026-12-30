"""Telemetry shared by standalone bridges and the desktop ROS publisher."""
import json
import sys
import time
from pathlib import Path
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import robot14_model as m


def json_msg(data):
    return String(data=json.dumps(data, ensure_ascii=False))


def fault_publisher(node, prefix):
    return node.create_publisher(String, prefix+'/faults',
                                 QoSProfile(depth=20, durability=DurabilityPolicy.TRANSIENT_LOCAL))


def valid(ids, f, health, nodes, latched, last_update, now):
    mask = m.member_mask(ids)
    return bool(not latched and f and f['members']==mask and f['acks']==mask
                and not f['fault'] and not f['pending'] and health and now-last_update<=.5
                and not m.bus_fault(health['can'],ids) and
                all(i in nodes and m.fresh(nodes[i], now, nodes[i]['phase']=='ACTIVE')
                    and not nodes[i]['faults'] and not nodes[i]['fault_word']
                    and nodes[i]['phase']!='FAULT' for i in ids))


def publish_group(node, rows, now):
    if any(n['phase'] not in ('IDLE','ACTIVE') or now-n['received']>.1 or
           n['received'] <= node.last_ids.get(n['id'],0) for n in rows):
        return
    joint = JointState(name=[f"can{m.topology(n['id'])[0]}_id{n['id']}" for n in rows])
    joint.header.stamp = node.get_clock().now().to_msg()
    joint.position = [n['p'] for n in rows]
    joint.velocity = [n['v'] for n in rows]
    if all(n['flags'] & 4 and n['fb_age']+(now-n['received'])*1000<=100 for n in rows):
        joint.effort = [n['t'] for n in rows]
    node.joints.publish(joint)
    node.last_ids = {n['id']:n['received'] for n in rows}


def main():
    # No serial handle, controller, ROS command subscriber or command publisher.
    rclpy.init(args=[])
    mask = int(sys.argv[1],0) if len(sys.argv)>1 else 0x3fff
    node = rclpy.create_node('robot14_desktop_feedback')
    prefix = m.ROS_REAL
    ids = m.group_ids(mask)
    status = node.create_publisher(String, prefix+'/status', 5)
    node.joints = node.create_publisher(JointState, prefix+'/joint_states', 5)
    node.last_ids = {}
    faults = fault_publisher(node, prefix)
    local = node.create_publisher(String, prefix+'/local_command', 10)
    print('READY', flush=True)
    try:
        for line in sys.stdin:
            row = json.loads(line)
            now = time.monotonic()
            if row['event']:
                faults.publish(json_msg(row['event']))
            if now-row['at']>.3 and not row['error']:
                continue
            for cmd in row['local']:
                local.publish(json_msg(cmd))
            nodes = {n['id']:n for n in row['nodes'] if n['id'] in ids}
            rows = [nodes[i] for i in ids if i in nodes]
            ready = not row['error'] and valid(ids,row['fsm'],row['health'],nodes,
                  row['latched'],min(row['fsm_rx'],row['health_rx']),now)
            state = {k:row[k] for k in ('fsm','health','kd','latched','bad','fault')}
            state.update(mode='desktop',nodes=rows,ready=ready,active=None,
                         note=row['fault']['summary'] if row['fault'] else '普通调试窗口共享反馈')
            # A shared desktop session may own several axes. Keep the per-axis
            # observations in nodes and only promote an unambiguous single one.
            tracks = [n['position_tracking'] for n in rows if n.get('position_tracking')]
            state['position_tracking'] = tracks[0] if ready and not row['fault'] and len(tracks)==1 else None
            status.publish(json_msg(state))
            if ready:
                publish_group(node, rows, now)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
