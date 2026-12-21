"""Real action, state and motion processes against loopback-only fake controllers."""
import os
from pathlib import Path
import signal
import socket
import struct
import subprocess
import tempfile
import threading
import time
import uuid

import pytest
import rclpy
from ament_index_python.packages import get_package_prefix
from control_msgs.action import FollowJointTrajectory as FJT
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from std_msgs.msg import String

URDF = ('<robot name="r"><link name="base"/><link name="tool"/>'
        '<joint name="a" type="continuous"><parent link="base"/><child link="tool"/>'
        '<limit effort="1" velocity="1"/></joint></robot>')


def listen():
    sock = socket.socket()
    sock.bind(('127.0.0.1', 0))
    sock.listen()
    sock.settimeout(5)
    return sock


def frame(kind, comm, payload, code=0):
    return struct.pack('<4i', 12 + len(payload), kind, comm, code) + payload


def read(sock):
    def exact(n):
        buf = b''
        while len(buf) < n:
            part = sock.recv(n - len(buf))
            if not part:
                raise EOFError
            buf += part
        return buf
    return exact(struct.unpack('<i', exact(4))[0])


class Rig:
    pos = 0.
    fault = 0
    status = True
    feedback = True
    fail = None
    delay = None
    connections = 0
    closing = False

    def serve(self):
        while not self.closing:
            try:
                peer, _ = self.motion.accept()
                self.peer = peer
                self.connections += 1
                with peer:
                    while True:
                        kind, comm, _, seq = struct.unpack_from('<4i', read(peer))
                        code = 2 if seq == self.fail else 1
                        self.points.append(seq)
                        print('TCP', self.connections, kind, comm, seq, code if comm == 2 else None)
                        if seq == self.delay:
                            time.sleep(1.2)
                        if comm == 2:
                            peer.sendall(frame(kind, 3, b'', code))
            except (OSError, EOFError):
                continue

    def pump(self, seconds, until=lambda: False):
        end = time.monotonic() + seconds
        while time.monotonic() < end and not until():
            if self.status:
                self.sock.sendall(frame(13, 1, struct.pack('<7i', 1, int(self.fault == 1),
                                                        0, int(self.fault == 2), 0, 2, 1)))
            if self.feedback:
                self.sock.sendall(frame(10, 1, struct.pack('<i10f', 0, self.pos, *([0]*9))))
            rclpy.spin_once(self.node, timeout_sec=0.02)
            time.sleep(.015)

    def wait(self, future, timeout=7):
        self.pump(timeout, future.done)
        assert future.done(), self.points
        return future.result()

    def goal(self, targets=(1.,), duration=.2, speed=0., accepted=True):
        goal = FJT.Goal()
        goal.trajectory.joint_names = ['a']
        for i, pos in enumerate(targets):
            pt = JointTrajectoryPoint(positions=[pos], velocities=[speed])
            pt.time_from_start = rclpy.duration.Duration(seconds=duration*(i+1)).to_msg()
            goal.trajectory.points.append(pt)
        handle = self.wait(self.action.send_goal_async(goal))
        assert handle.accepted == accepted
        return handle

    def result(self, handle, status, ok=False):
        reply = self.wait(handle.get_result_async())
        print('result', reply.status, reply.result.error_code, reply.result.error_string)
        assert reply.status == status
        assert (reply.result.error_code == 0) == ok
        if not ok:
            assert reply.result.error_string
        return reply.result


@pytest.fixture(params=['streaming', 'download'])
def rig(request):
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ['ROS_DOMAIN_ID'] = '173'
    rclpy.init()
    r = Rig()
    r.mode = request.param
    r.status = request.function != test_legacy_status
    r.points = []
    r.motion = listen()
    state = listen()
    ns = '/loop_' + uuid.uuid4().hex
    r.node = rclpy.create_node('tester', namespace=ns)
    r.action = ActionClient(r.node, FJT, 'joint_trajectory_action')
    r.samples = []
    r.node.create_subscription(JointState, 'joint_states', r.samples.append, 10)
    exe = Path(get_package_prefix('industrial_robot_client')) / 'lib/industrial_robot_client'
    action_log = tempfile.TemporaryFile()
    processes = []
    if r.mode == 'fake':
        r.commands = []
        r.node.create_subscription(JointTrajectory, '_industrial/trajectory',
                                   lambda msg: r.commands.append(msg.header.frame_id), 10)
        r.events = r.node.create_publisher(String, '_industrial/transfer', 10)

    worker = threading.Thread(target=r.serve, daemon=True)
    worker.start()
    try:
        for name, sock in [('robot_state', state), ('motion_'+r.mode+'_interface', r.motion),
                           ('joint_trajectory_action', None)]:
            if sock is r.motion and r.mode == 'fake':
                continue
            args = [exe/name, '--ros-args', '-r', '__ns:='+ns, '-p', 'robot_description:='+URDF,
                    '-p', 'use_sim_time:=true', '--log-level', 'error']
            if not sock and request.function == test_motion_only_limit:
                args[args.index('robot_description:='+URDF)] = 'controller_joint_names:=[a]'
            if sock:
                args += ['-p', 'robot_ip_address:=127.0.0.1', '-p', f'port:={sock.getsockname()[1]}']
            elif r.mode != 'fake':
                args += ['-p', 'execution_timeout:=2.0']
            if sock:
                processes.append(subprocess.Popen(args))
            else:
                args[args.index('--log-level') + 1] = 'info'
                processes.append(subprocess.Popen(args, stdout=action_log, stderr=subprocess.STDOUT))
        r.sock, _ = state.accept()
        r.sock.settimeout(2)
        assert r.action.wait_for_server(timeout_sec=5)
        # Graph discovery at the test node can precede DDS matching at the action server.
        def ready():
            return r.samples and b'Initial feedback and motion channel ready' in os.pread(
                action_log.fileno(), 65536, 0)
        r.pump(7, ready)
        assert ready(), os.pread(action_log.fileno(), 65536, 0)
        r.pump(.08)
        yield r
    finally:
        r.closing = True
        begin = time.monotonic()
        for proc in processes:
            proc.send_signal(signal.SIGINT)
        for proc in processes:
            try:
                proc.wait(timeout=7)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
        print(os.pread(action_log.fileno(), 65536, 0).decode(errors='replace'))
        action_log.close()
        state.close()
        r.motion.close()
        if hasattr(r, 'sock'):
            r.sock.close()
        r.node.destroy_node()
        rclpy.shutdown()
        assert time.monotonic() - begin < 4
        assert [p.returncode for p in processes] == [0] * len(processes)


def test_validation_and_return(rig):
    r = rig
    r.goal([0.], speed=2., accepted=False)
    assert not r.points
    h = r.goal([0., 1., 0.])
    future = h.get_result_async()
    r.pump(.7)
    assert not future.done()
    assert r.points == ([0, 1, 2] if r.mode == 'streaming' else [-1, 1, -3])
    r.pos = 1.
    r.pump(.1)
    r.pos = 0.
    r.result(h, 4, True)
    if os.environ.get('MOVEIT_PROBE'):
        proc = subprocess.Popen([os.environ['MOVEIT_PROBE'], '--ros-args', '-r',
                                 '__ns:='+r.node.get_namespace()])
        r.pump(7, lambda: proc.poll() is not None)
        assert proc.wait(timeout=1) == 0
    h = r.goal([0.])
    r.pos = .006
    r.pump(.3)
    check = h.get_result_async()
    r.pump(.1)
    assert not check.done()
    r.pos = .004
    r.result(h, 4, True)


def test_fault_deadline(rig):
    r = rig
    for fault in [1, 2]:
        h = r.goal()
        r.pump(.09)
        r.fault = fault
        assert 'error' in r.result(h, 6).error_string or fault == 1
        assert r.points[-1] == -4
        r.goal(accepted=False)
        r.fault = 0
        r.pump(.12)
    start = time.monotonic()
    h = r.goal(duration=60)
    assert 'timeout' in r.result(h, 6).error_string
    assert 1.95 < time.monotonic() - start < 2.6
    h = r.goal()
    r.feedback = False
    assert 'feedback' in r.result(h, 6).error_string


def test_cancel_preempt(rig):
    r = rig
    h = r.goal()
    r.pump(.12)
    next_goal = r.goal()
    r.result(h, 6)
    r.pump(.15)
    assert r.points.index(-4) < len(r.points)-1
    assert r.wait(next_goal.cancel_goal_async()).goals_canceling
    r.result(next_goal, 5, True)
    h = r.goal()
    r.fail = -4
    assert r.wait(h.cancel_goal_async()).goals_canceling
    assert 'STOP' in r.result(h, 5).error_string
    r.goal(accepted=False)


def test_transfer_failure(rig):
    r = rig
    if r.mode == 'streaming':
        for attr in ['fail', 'delay']:
            setattr(r, attr, 1)
            h = r.goal([0., .5, 1.])
            r.result(h, 6)
            assert r.points[-3:] == [0, 1, -4]
            setattr(r, attr, None)
        assert r.connections == 3
    r.result(r.goal([0.]), 4, True)
    r.status = False
    h = r.goal()
    r.pump(.1)
    assert r.wait(h.cancel_goal_async()).goals_canceling
    r.goal(accepted=False)
    assert 'STOP' in r.result(h, 5).error_string
    r.goal(accepted=False)


def test_relay(rig):
    r = rig
    r.feedback = False
    # Drain startup samples in publisher order, even during concurrent DDS discovery.
    r.sock.sendall(frame(10, 1, struct.pack('<i10f', 0, .25, *([0]*9))))
    r.pump(2, lambda: r.samples[-1].position[0] == .25)
    assert r.samples[-1].position[0] == .25
    count = len(r.samples)
    r.sock.sendall(frame(10, 2, b''))
    assert struct.unpack_from('<3i', read(r.sock)) == (10, 3, 2)
    for x in [float('nan'), float('inf'), 0.5]:
        r.sock.sendall(frame(10, 2, struct.pack('<i10f', 0, x, *([0]*9))))
        assert struct.unpack_from('<3i', read(r.sock)) == (10, 3, 1 if x == .5 else 2)
        r.pump(1 if x == .5 else .1, lambda: len(r.samples) > count)
        assert len(r.samples) == count + int(x == .5)
        assert r.samples[-1].position[0] == (.5 if x == .5 else .25)


def test_status_and_feedback(rig):
    r = rig
    r.status = False
    r.pump(2.15)
    r.goal(accepted=False)
    r.status = True
    r.pump(.12)
    h = r.goal()
    r.pos = float('nan')
    r.pump(1.15)
    r.feedback = False
    assert 'feedback' in r.result(h, 6).error_string


def test_blocked_stop(rig):
    r = rig
    r.delay = -4
    h = r.goal()
    r.pump(.1)
    assert r.wait(h.cancel_goal_async()).goals_canceling
    assert not r.wait(h.cancel_goal_async()).goals_canceling
    r.goal(accepted=False)
    assert 'STOP' in r.result(h, 5).error_string
    assert r.points.count(-4) == 1
    r.goal(accepted=False)


def test_legacy_status(rig):
    r = rig
    r.result(r.goal([0.]), 4, True)
    h = r.goal()
    assert r.wait(h.cancel_goal_async()).goals_canceling
    assert 'rest unconfirmed' in r.result(h, 5).error_string


def test_shutdown_blocked(rig):
    r = rig
    r.delay = 0 if r.mode == 'streaming' else -4
    h = r.goal()
    if r.mode == 'download':
        assert r.wait(h.cancel_goal_async()).goals_canceling
    r.pump(.25, lambda: r.delay in r.points)
    assert r.delay in r.points


def test_motion_only_limit(rig):
    rig.result(rig.goal([0.], speed=2.), 6)
    assert not rig.points


def test_disconnect(rig):
    r = rig
    h = r.goal([0.], duration=.7)
    r.pump(.3)
    r.peer.shutdown(socket.SHUT_RDWR)
    r.result(h, 6)
    assert r.points[-1] == -4
    assert r.connections == 2


def test_service_recovery(rig):
    from industrial_msgs.srv import CmdJointTrajectory
    r = rig
    client = r.node.create_client(CmdJointTrajectory, 'joint_path_command')
    assert client.wait_for_service(timeout_sec=3.)
    req = CmdJointTrajectory.Request()
    req.trajectory.joint_names = ['a']
    req.trajectory.points = [JointTrajectoryPoint(positions=[0.])]
    if r.mode == 'streaming':
        r.fail = 0
        assert r.wait(client.call_async(req)).code.val == 1
        r.pump(.2)
        assert r.points == [0]
        r.fail = None
    assert r.wait(client.call_async(req)).code.val == 1
    r.pump(.2)
    assert r.points == ([0, 0] if r.mode == 'streaming' else [-1, -3])
    assert r.connections == (2 if r.mode == 'streaming' else 1)


def test_cancel_queue(rig):
    r = rig
    h = r.goal([1.] * 200, duration=.01)
    r.pump(.4, lambda: len(r.points) > 0)
    assert r.wait(h.cancel_goal_async()).goals_canceling
    r.result(h, 5, True)
    r.pump(.1)
    assert r.points[-1] == -4
    assert -3 not in r.points and 1 < len(r.points) < 201


@pytest.mark.parametrize('rig', ['fake'], indirect=True)
def test_stale_results(rig):
    r = rig
    h = r.goal([0.])
    r.pump(.3, lambda: len(r.commands) == 1)
    first = r.commands[0]
    r.events.publish(String(data='rejected/'+first))
    r.result(h, 6)
    h = r.goal([0.])
    r.pump(.3, lambda: len(r.commands) == 3)
    second = r.commands[-1]
    assert second != first
    r.events.publish(String(data='accepted/'+second))
    for event in ['sent/', 'confirmed/', 'failed/', 'stopped/']:
        r.events.publish(String(data=event+first))
    result = h.get_result_async()
    r.pump(.45)
    assert not result.done()
    assert len(r.commands) == 3
    r.events.publish(String(data='sent/'+second))
    r.pump(.4, lambda: len(r.commands) == 4)
    assert r.commands[-1] == 'check/'+second
    r.events.publish(String(data='confirmed/'+first))
    r.pump(.15)
    assert not result.done()
    r.events.publish(String(data='confirmed/'+second))
    r.result(h, 4, True)
    h = r.goal()
    r.pump(.3, lambda: len(r.commands) == 6)
    third = r.commands[-1]
    r.events.publish(String(data='accepted/'+third))
    r.events.publish(String(data='sent/'+third))
    result = h.get_result_async()
    r.pump(2.2)
    assert not result.done()
    assert r.wait(h.cancel_goal_async()).goals_canceling
    r.events.publish(String(data='stopped/'+second))
    assert 'STOP response timeout' in r.result(h, 5).error_string
    r.goal(accepted=False)


def test_failed_handover(rig):
    r = rig
    h = r.goal()
    r.pump(.09)
    r.fail = -4
    next_goal = r.goal()
    assert 'STOP' in r.result(h, 6).error_string
    assert 'blocked' in r.result(next_goal, 6).error_string
    assert r.points == ([0, -4] if r.mode == 'streaming' else [-1, -3, -4])


def test_server_unavailable(rig):
    r = rig
    r.closing = True
    r.motion.close()
    r.peer.shutdown(socket.SHUT_RDWR)
    r.pump(.1)
    r.result(r.goal([0.]), 6)
    r.pump(.1)
    assert not r.points
