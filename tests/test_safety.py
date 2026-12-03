import math
import socket
import subprocess
import sys
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sdk_worker import CommandState, Runner, PACKET


class Clock:
    def __init__(self): self.t = 10.
    def __call__(self): return self.t


class FakeClient:
    def __init__(self): self.calls = []
    def Move(self, *args, **kwargs): self.calls.append(('move', args, kwargs))
    def StopMove(self): self.calls.append(('stop',))


class SafetyTests(unittest.TestCase):
    def setUp(self):
        self.clock=Clock(); self.client=FakeClient(); self.runner=Runner(self.client,self.clock)
    def packet(self, seq, values=(.1,.08,.2), deadman=True, stamp=None):
        return PACKET.pack(seq, self.clock.t if stamp is None else stamp, *values, deadman)
    def test_motion_requires_fresh_held_deadman_then_stop(self):
        self.runner.state.receive(self.packet(1,deadman=False));self.runner.tick()
        self.assertEqual(self.client.calls, [])
        self.runner.state.receive(self.packet(2));self.runner.tick()
        self.assertEqual(self.client.calls[-1],('move',(.1,.08,.2),{'continous_move':False}))
        self.runner.state.receive(self.packet(3,deadman=False));self.runner.tick()
        self.assertEqual(self.client.calls[-1],('stop',))
    def test_lost_command_stops_and_replayed_packets_do_not_extend_timeout(self):
        self.runner.state.receive(self.packet(1,deadman=False));self.runner.tick()
        packet=self.packet(2);self.runner.state.receive(packet);self.runner.tick()
        self.clock.t+=.20
        self.assertFalse(self.runner.state.receive(packet))
        self.clock.t+=.06;self.runner.tick()
        self.assertEqual(self.client.calls[-1],('stop',))
    def test_robot_state_loss_stops_and_requires_release_before_resuming(self):
        self.runner.state.receive(self.packet(1,deadman=False));self.runner.tick(online=True)
        self.runner.state.receive(self.packet(2));self.runner.tick(online=True)
        self.runner.tick(online=False);self.assertEqual(self.client.calls[-1],('stop',))
        self.runner.state.receive(self.packet(3));self.runner.tick(online=True)
        self.assertEqual(self.client.calls[-1],('stop',))
        self.runner.state.receive(self.packet(4,deadman=False));self.runner.tick(online=True)
        self.runner.state.receive(self.packet(5));self.runner.tick(online=True)
        self.assertEqual(self.client.calls[-1][0],'move')
    def test_rejected_locomotion_stops_until_released(self):
        self.runner.state.receive(self.packet(1,deadman=False));self.runner.tick()
        self.client.last_code = -42
        self.runner.state.receive(self.packet(2));self.runner.tick()
        self.assertEqual(self.runner.last_error,-42)
        self.assertEqual(self.client.calls[-1],('stop',))
        self.runner.state.receive(self.packet(3));self.runner.tick()
        self.assertEqual(self.client.calls[-1],('stop',))
        self.runner.state.receive(self.packet(4,deadman=False));self.runner.tick()
        self.assertIsNone(self.runner.last_error)
    def test_invalid_stale_and_out_of_bound_commands_are_rejected(self):
        for packet in (b'bad',self.packet(1,(math.nan,0,0)),self.packet(1,(.21,0,0)),self.packet(1,stamp=9.0),self.packet(1,stamp=11.0)):
            self.assertFalse(self.runner.state.receive(packet))
        self.runner.tick();self.assertEqual(self.client.calls,[])
    def test_worker_ipc_dry_run_and_timeout(self):
        parent,child=socket.socketpair(socket.AF_UNIX,socket.SOCK_DGRAM)
        worker=Path(__file__).resolve().parents[1]/'sdk_worker.py'
        p=subprocess.Popen([sys.executable,str(worker),'--fd',str(child.fileno()),'--interface','test'],pass_fds=(child.fileno(),),stdout=subprocess.PIPE,text=True)
        child.close();parent.settimeout(3)
        try:
            self.assertEqual(parent.recv(100),b'READY_DRY')
            self.assertEqual(parent.recv(100),b'ROBOT_ONLINE')
            parent.send(PACKET.pack(1,time.monotonic(),0.,0.,0.,False))
            time.sleep(.10)
            parent.send(PACKET.pack(2,time.monotonic(),.1,0.,0.,True))
            deadline=time.monotonic()+2
            lines=[]
            while time.monotonic()<deadline and len(lines)<3:
                line=p.stdout.readline()
                if line: lines.append(line.strip())
                if 'TEST: (0.0, 0.0, 0.0)' in lines and any('0.1' in x for x in lines):break
            self.assertTrue(any('0.1' in x for x in lines),lines)
            self.assertIn('TEST: (0.0, 0.0, 0.0)',lines)
        finally:
            parent.close();p.terminate();p.wait(timeout=2);p.stdout.close()

if __name__ == '__main__': unittest.main()
