#!/usr/bin/env python3
"""Isolated Unitree SDK worker; receives local operator commands, never ROS."""
import argparse
import math
import os
import re
import select
import signal
import socket
import struct
import time

PACKET = struct.Struct('<Qdddd?')  # seq, monotonic timestamp, vx, vy, yaw, deadman
MAX_SPEED = (.20, .15, .35)  # initial software bounds; not robot specifications
COMMAND_TIMEOUT = .25


class CommandState:
    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.seq = 0
        self.at = None
        self.velocity = (0., 0., 0.)
        self.deadman = False

    def receive(self, data):
        if len(data) != PACKET.size:
            return False
        seq, stamp, vx, vy, yaw, deadman = PACKET.unpack(data)
        now = self.clock()
        values = (vx, vy, yaw)
        if (seq <= self.seq or not math.isfinite(stamp) or stamp > now + .05 or
                now - stamp > COMMAND_TIMEOUT or
                not all(math.isfinite(x) and abs(x) <= limit + 1e-8
                        for x, limit in zip(values, MAX_SPEED))):
            return False
        self.seq, self.at, self.velocity, self.deadman = seq, stamp, values, deadman
        return True

    def wanted(self):
        if self.at is None or self.clock() - self.at >= COMMAND_TIMEOUT or not self.deadman:
            return (0., 0., 0.)
        return self.velocity


class Runner:
    def __init__(self, client=None, clock=time.monotonic):
        self.client = client
        self.state = CommandState(clock)
        self.moving = False
        self.released_since_online = False
        self.last_error = None

    def tick(self, online=True):
        # Do not resume a held command after a telemetry interruption.
        if not online:
            self.released_since_online = False
        elif (not self.state.deadman and self.state.at is not None and
              self.state.clock() - self.state.at < COMMAND_TIMEOUT):
            self.released_since_online = True
            self.last_error = None
        velocity = self.state.wanted() if online and self.released_since_online else (0., 0., 0.)
        moving = any(abs(x) > 1e-4 for x in velocity)
        if moving:
            if self.client:
                self.client.Move(*velocity, continous_move=False)
                code = getattr(self.client, 'last_code', 0)
                if code != 0:
                    self.last_error = code
                    self.released_since_online = False
                    self.client.StopMove()
                    self.moving = False
                    return (0., 0., 0.)
        elif self.moving:
            if self.client:
                self.client.StopMove()
        self.moving = moving
        return velocity

    def stop(self):
        if self.client:
            self.client.StopMove()
        self.moving = False


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--fd', type=int, required=True)
    p.add_argument('--interface', required=True)
    p.add_argument('--real', action='store_true')
    a = p.parse_args()
    sock = socket.socket(fileno=a.fd)
    sock.setblocking(False)
    client = None
    subscriber = None
    last_robot_state = [0.]
    if a.real:
        import unitree_sdk2py.core.channel as channel
        from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
        # The locally supplied SDK enables CycloneDDS config tracing by
        # default; that tracing aborts with the distro CycloneDDS 0.10.4.
        # Suppress only the SDK tracing block, leaving network selection intact.
        channel.ChannelConfigHasInterface = re.sub(
            r'<Tracing>.*?</Tracing>', '', channel.ChannelConfigHasInterface, flags=re.S)
        channel.ChannelFactoryInitialize(0, a.interface)
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_
        subscriber = channel.ChannelSubscriber('rt/lowstate', LowState_)
        subscriber.Init(lambda _msg: last_robot_state.__setitem__(0, time.monotonic()), 10)
        class ObservedLocoClient(LocoClient):
            # Move/StopMove do not return the RPC result in this SDK version.
            # Observe the existing SDK call without issuing another command.
            last_code = 0
            def _Call(self, api_id, parameter):
                result = super()._Call(api_id, parameter)
                self.last_code = result[0]
                return result
        client = ObservedLocoClient()
        client.SetTimeout(.2)
        client.Init()
    runner = Runner(client)
    running = True

    def stop_signal(_sig, _frame):
        nonlocal running
        running = False

    signal.signal(signal.SIGTERM, stop_signal)
    signal.signal(signal.SIGINT, stop_signal)
    sock.send(b'READY_REAL' if client else b'READY_DRY')
    last_report = None
    parent_pid = os.getppid()
    next_tick = time.monotonic()
    previous_online = None
    previous_error = None
    try:
        while running and os.getppid() == parent_pid:
            wait = max(0., min(.05, next_tick - time.monotonic()))
            readable, _, _ = select.select([sock], [], [], wait)
            if readable:
                # Consume the entire backlog so outdated commands cannot be
                # executed late after a delayed SDK call.
                while True:
                    try:
                        data = sock.recv(256)
                        if not data:
                            running = False
                            break
                        runner.state.receive(data)
                    except BlockingIOError:
                        break
            if time.monotonic() >= next_tick:
                online = not a.real or (last_robot_state[0] > 0 and time.monotonic() - last_robot_state[0] < 1.)
                if online != previous_online:
                    sock.send(b'ROBOT_ONLINE' if online else b'ROBOT_OFFLINE')
                    previous_online = online
                velocity = runner.tick(online)
                if runner.last_error != previous_error:
                    if runner.last_error is not None:
                        sock.send(('CONTROL_ERROR:' + str(runner.last_error)).encode('ascii'))
                    previous_error = runner.last_error
                if not client and velocity != last_report:
                    print('TEST:', tuple(round(v, 3) for v in velocity), flush=True)
                    last_report = velocity
                next_tick = time.monotonic() + 1.0 / 15.0
    finally:
        try:
            runner.stop()
        finally:
            if subscriber:
                subscriber.Close()
            sock.close()


if __name__ == '__main__':
    main()
