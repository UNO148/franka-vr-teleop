"""Explicit physical test: six 70/80mm moves via ROS Move action, no arm control."""
import json
import time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from franka_msgs.action import Move

rclpy.init()
n = Node('compare_gripper_latency')
c = ActionClient(n, Move, '/franka_gripper/move')
stop = n.create_client(Trigger, '/franka_gripper/stop')
state = {'width': None, 'received': 0., 'start': None, 'initial': None, 'onset': None}
def feedback(m):
    if len(m.position) != 2:
        return
    state['width'] = sum(m.position)
    state['received'] = time.monotonic()
    if state['start'] is not None and state['onset'] is None and abs(state['width']-state['initial']) >= .0005:
        state['onset'] = (state['received']-state['start'])*1000
n.create_subscription(JointState, '/franka_gripper/joint_states', feedback, 1)
def until(predicate, seconds):
    deadline = time.monotonic()+seconds
    while not predicate():
        if time.monotonic() > deadline:
            raise TimeoutError('ROS response deadline exceeded')
        rclpy.spin_once(n, timeout_sec=.01)
rows=[]
try:
    until(lambda: c.server_is_ready() and state['width'] is not None, 10)
    if not .078 <= state['width'] <= .081:
        raise RuntimeError('Expected initially open hand, refusing test')
    for target in [.07, .08]*3:
        if time.monotonic()-state['received'] > .2:
            raise RuntimeError('Stale gripper feedback')
        state.update(start=time.monotonic(), initial=state['width'], onset=None)
        g = Move.Goal(); g.width=target; g.speed=.1
        f=c.send_goal_async(g)
        until(f.done, 3)
        accepted_ms=(time.monotonic()-state['start'])*1000
        h=f.result()
        if not h.accepted:
            raise RuntimeError('Goal rejected')
        result=h.get_result_async()
        until(result.done, 10)
        elapsed=(time.monotonic()-state['start'])*1000
        r=result.result()
        row=dict(target=target, initial=state['initial'], accepted_ms=accepted_ms,
                 onset_ms=state['onset'], total_ms=elapsed, success=r.result.success, status=r.status)
        rows.append(row); print(json.dumps(row), flush=True)
        Path('log/real_runtime/gripper-compare-ros.json').write_text(json.dumps(rows, indent=2))
        state['start']=None
        if not r.result.success or state['onset'] is None:
            raise RuntimeError('Move unsuccessful or no motion observed')
        # Settle using callbacks, not a queued second motion.
        end=time.monotonic()+.3
        until(lambda: time.monotonic()>=end, 1)
except BaseException:
    if stop.service_is_ready():
        f=stop.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(n,f,timeout_sec=2)
    raise
finally:
    n.destroy_node(); rclpy.shutdown()
