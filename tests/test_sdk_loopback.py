"""SDK integration in domain 97 on loopback only; no physical robot traffic."""
import os
import subprocess
import sys
import unittest
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))


class LocalDdsTest(unittest.TestCase):
    def test_sdk_roundtrip_and_state(self):
        code = r'''
import json, re, threading, time
import unitree_sdk2py.core.channel as ch
from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
from unitree_sdk2py.idl.unitree_api.msg.dds_ import Request_, Response_, ResponseHeader_, ResponseStatus_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowState_
ch.ChannelConfigHasInterface=re.sub(r'<Tracing>.*?</Tracing>','',ch.ChannelConfigHasInterface,flags=re.S)
ch.ChannelFactoryInitialize(97,'lo')
seen=threading.Event()
state_sub=ch.ChannelSubscriber('rt/lowstate',LowState_);state_sub.Init(lambda msg:seen.set(),10)
state_pub=ch.ChannelPublisher('rt/lowstate',LowState_);state_pub.Init()
requests=[]
reply=ch.ChannelPublisher('rt/api/loco/response',Response_);reply.Init()
def on_request(r):
 requests.append((r.header.identity.api_id,json.loads(r.parameter)))
 reply.Write(Response_(ResponseHeader_(r.header.identity,ResponseStatus_(0)),'',[]))
sub=ch.ChannelSubscriber('rt/api/loco/request',Request_);sub.Init(on_request,10)
client=LocoClient();client.SetTimeout(1);client.Init()
for _ in range(20):
 state_pub.Write(unitree_hg_msg_dds__LowState_())
 if seen.wait(.1):break
assert seen.is_set(), 'DDS lowstate missing'
client.Move(.1,.08,.2,continous_move=False);client.StopMove()
time.sleep(.1)
assert len(requests)==2,requests
assert requests[0][0]==7105 and requests[0][1]['velocity']==[.1,.08,.2] and requests[0][1]['duration']==1
assert requests[1][0]==7105 and requests[1][1]['velocity']==[0.,0.,0.]
sub.Close();reply.Close();state_sub.Close();state_pub.Close()
'''
        env = os.environ.copy()
        env.pop('CYCLONEDDS_URI', None)
        home = env.get('CYCLONEDDS_HOME')
        if home:
            env['LD_LIBRARY_PATH'] = str(Path(home) / 'lib') + (':' + env['LD_LIBRARY_PATH'] if env.get('LD_LIBRARY_PATH') else '')
        probe=subprocess.run([sys.executable,'-c','import unitree_sdk2py, cyclonedds'],env=env,capture_output=True,text=True)
        if probe.returncode:
            self.skipTest('Unitree SDK and CycloneDDS not available in this environment')
        result=subprocess.run([sys.executable,'-c',code],env=env,
                              capture_output=True,text=True,timeout=15)
        self.assertEqual(result.returncode,0,result.stdout+'\n'+result.stderr)


if __name__=='__main__':unittest.main()
