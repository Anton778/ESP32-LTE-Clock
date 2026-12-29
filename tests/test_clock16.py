# SPDX-License-Identifier: GPL-3.0-only
"""Tests of additional 2026-12-27 functions with independent pycrate UPER vectors."""
import pytest
import datetime as dt
from pycrate_asn1dir import RRCLTE
from test_decoder import run, native, block, encode, FIXTURES, PROOF, NO_TIME, EXPIRED, OK, LEAP
import numpy as np
from test_decoder import turbo_encode,rate_matching_turbo,floats

E=RRCLTE.EUTRA_RRC_Definitions
type16='sib16-v1130'
enum16='sibType16-v1130'

def sib16(ticks, options=0, leap=18):
    d={'timeInfoUTC-r11':ticks}
    if options&1:d['dayLightSavingTime-r11']=(2,2)
    if options&2:d['leapSeconds-r11']=leap
    if options&4:d['localTimeOffset-r11']=28
    return (type16,{'timeInfo-r11':d})

def get(native,tmp_path,cmd,b):
    fn=tmp_path/'input.bin'
    fn.write_bytes(b)
    return run(native,cmd,fn)

@pytest.mark.parametrize('bits', range(8))
def test_time16_optional_fields_and_utc(native,tmp_path,bits):
    # 1972-01-01 + 27 leap seconds through 2026. No host clock input.
    origin=dt.datetime(1972,1,1,tzinfo=dt.timezone.utc)
    instant=dt.datetime(2026,12,27,17,0,9,tzinfo=dt.timezone.utc)
    ticks=(2272060800+int((instant-origin).total_seconds())+27)*100+86
    data=encode([sib16(ticks,bits)])
    assert get(native,tmp_path,'rrc16',data)==[OK,int(instant.timestamp())*1000000+860000]

def test_shared_message_and_optional_time(native,tmp_path):
    ticks=PROOF['ticks']
    data=encode([('sib9',{'hnb-Name':b'LTE'}), ('sib8',block(ticks)),sib16(252495360900+ticks,7)])
    assert get(native,tmp_path,'rrc16',data+b'\0'*3)==[OK,PROOF['unix_us']]
    assert get(native,tmp_path,'rrc',data)['unix_us']==PROOF['unix_us']
    assert get(native,tmp_path,'rrc16',encode([(type16,{})]))==[NO_TIME,0]

def test_truncated_and_inconsistent(native,tmp_path):
    ticks=252495360900+PROOF['ticks']
    d=encode([sib16(ticks,7)])
    for n in range(1,len(d)):
        assert get(native,tmp_path,'rrc16',d[:n])[0]!=OK
    for b in [d+b'\x08',encode([sib16(ticks,2,17)]),encode([sib16(ticks),sib16(ticks)]),encode([sib16(0)])]:
        assert get(native,tmp_path,'rrc16',b)[0]!=OK
    assert get(native,tmp_path,'rrc16',encode([sib16((1814140800+2208988800+27)*100)]))[0]==EXPIRED
    assert get(native,tmp_path,'rrc16',encode([sib16((1483228800+2208988800+26)*100)]))[0]==LEAP

@pytest.mark.parametrize('has8,has16',[(False,False),(False,True),(True,False),(True,True)])
def test_schedule(native,tmp_path,has8,has16):
    recorded=run(native,'rf',FIXTURES/'sib1-raw.u32',947864.7,284,5)
    b=E.BCCH_DL_SCH_Message
    b.from_uper(bytes.fromhex(recorded['payload']))
    d=b.get_val()
    L=d['message'][1][1]['schedulingInfoList']
    L[1]['sib-MappingInfo']=['sibType5']+(['sibType8'] if has8 else [])
    L[2]['si-Periodicity']='rf32'
    if has16:L[2]['sib-MappingInfo'].append(enum16)
    b.set_val(d)
    vals=get(native,tmp_path,'schedule',b.to_uper())
    assert vals[:3]==[OK if has8 or has16 else NO_TIME,has8,has16]
    if has8:assert vals[3:5]==[20,64]
    if has16:assert vals[5:]==[40,32]

def test_priorities(native):
    f=run(native,'localplan')
    old=run(native,'scanplan')
    assert set(f)==set(i for i,lo in old) and len(set(f))==len(f)
    assert f[:11]==[26050,26125,25850,25825,25950,18725,21475,21625,18476,18601,21200]
    assert 26550 in f[:40] and 18600 in f[:50]

@pytest.mark.parametrize('rv',range(4))
def test_sib16_transport(native,tmp_path,rv):
    payload=encode([sib16(PROOF['ticks']+252495360900,7)]).ljust(13,b'\0')
    v=np.array(turbo_encode(payload))
    bits=np.array([v[i,j] for i,j in rate_matching_turbo(v.shape[1],882,rv)],float)
    r=run(native,'turbo',floats(tmp_path,4*(1-2*bits)),len(payload)*8,rv)
    assert r['transport_status']==0
    assert get(native,tmp_path,'rrc16',bytes.fromhex(r['payload']))==[OK,PROOF['unix_us']]
