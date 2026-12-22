"""アクションサーバーをダミーで動かし、ブリッジの扱いを確かめる(#93、レビューの直し)。
ネットワークなしで動く(同じプロセスの中で、ブリッジの口のつもりを立てる)。実機・go2d1_ctrl・LiDAR は使わない"""
import threading
import time

import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Empty
from std_srvs.srv import SetBool

from go2d1_crossing_interfaces.action import CrossStiffener


class FakeBridge(Node):
    """#92 の ~/set_enabled と ~/keep_disabled のつもり。hang_false なら false に答えない(止まってはいる)"""

    def __init__(self):
        super().__init__('fake_bridge')
        self.calls, self.keeps, self.hang_false = [], 0, False
        g = ReentrantCallbackGroup()
        self.create_service(SetBool, '/cmd_vel_to_sport_node/set_enabled', self._on_set, callback_group=g)
        self.create_subscription(Empty, '/cmd_vel_to_sport_node/keep_disabled', self._on_keep, 10, callback_group=g)

    def _on_set(self, req, res):
        self.calls.append(req.data)
        if not req.data and self.hang_false:
            time.sleep(2.0)   # サーバーの bridge_timeout_s(1.0)より長く答えない
        res.success = True
        return res

    def _on_keep(self, _):
        self.keeps += 1


@pytest.fixture(scope='module')
def ros():
    rclpy.init(args=['--ros-args', '-p', 'dummy:=true', '-p', 'dummy_wait_s:=2.0', '-p', 'bridge_timeout_s:=1.0',
                     '-p', 'bridge_keep_period_s:=0.2'])
    from go2d1_crossing.crossing_server import CrossingServer
    server, bridge, client_node = CrossingServer(), FakeBridge(), Node('test_client')
    ex = MultiThreadedExecutor(num_threads=6)
    for n in (server, bridge, client_node):
        ex.add_node(n)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    client = ActionClient(client_node, CrossStiffener, 'cross_stiffener')
    assert client.wait_for_server(timeout_sec=5.0)
    yield server, bridge, client
    ex.shutdown()
    rclpy.shutdown()


def _wait(fut, t=15.0):
    end = time.time() + t
    while not fut.done() and time.time() < end:
        time.sleep(0.02)
    assert fut.done()
    return fut.result()


def _send(client):
    return _wait(client.send_goal_async(CrossStiffener.Goal(use_amcl=False)))


def test_dummy_ok_keeps_bridge_off_and_rejects_second(ros):
    server, bridge, client = ros
    bridge.calls, bridge.keeps, bridge.hang_false = [], 0, False
    gh = _send(client)
    assert gh.accepted
    time.sleep(0.5)
    gh2 = _send(client)                        # 跨いでいる途中の 2 つめは断る
    assert not gh2.accepted
    r = _wait(gh.get_result_async()).result
    assert r.success and r.stage == 'done'
    assert bridge.calls == [False, True]       # 止めて、再開
    assert bridge.keeps >= 5                    # 止めている間(約 2 秒)「まだ止めておく」を送った
    n = bridge.keeps
    time.sleep(0.6)
    assert bridge.keeps == n                    # 終わったら送らない


def test_bridge_off_timeout_still_resumes(ros):
    server, bridge, client = ros
    bridge.calls, bridge.keeps, bridge.hang_false = [], 0, True
    gh = _send(client)
    r = _wait(gh.get_result_async()).result
    bridge.hang_false = False
    time.sleep(1.5)
    assert not r.success and r.stage == 'bridge_off'
    assert bridge.calls[:1] == [False] and True in bridge.calls   # 答えなくても、やめるときに再開を試した


def test_unexpected_exception_restores(ros):
    server, bridge, client = ros
    bridge.calls, bridge.keeps, bridge.hang_false = [], 0, False
    orig = server._run_dummy

    def broken():
        server.set_bridge(False)
        raise RuntimeError('わざと')
    server._run_dummy = broken
    try:
        r = _wait(_send(client).get_result_async()).result
    finally:
        server._run_dummy = orig
    assert not r.success and 'わざと' in r.reason
    assert bridge.calls == [False, True]        # 受け渡す前なので再開した
    gh = _send(client)                          # 鍵が外れていて、次の goal を受けられる
    assert gh.accepted
    assert _wait(gh.get_result_async()).result.success
