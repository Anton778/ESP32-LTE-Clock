# SPDX-License-Identifier: GPL-3.0-only
"""Isolated synthetic 20 MHz SI snapshots. No transmitter, live clock or UE."""
import json
import subprocess
import pytest
from test_decoder import run, native, FIXTURES
from test_clock16 import E
from test_profiles import toy_rx
from test_siso import pbch_raw, path_test


@pytest.mark.parametrize('pci,cfi,agg,corr,mid,rv,start,side', [
    (343,2,8,-26796,-200000,0,0,-1),
    (343,2,8,-26947,-200000,3,0,-1),
    (360,1,4,-26221,0,0,0,-1),
    (127,2,8,21400,0,0,93,1),
    (180,2,4,0,500000,2,93,1),
    (180,2,4,0,-500000,1,0,-1),
])
def test_localized_edges(native,tmp_path,pci,cfi,agg,corr,mid,rv,start,side):
    p=tmp_path/'rx.u32'
    payload=bytes(range(22))
    for delta in [0,-side*3000000]:
        offset=delta+corr+mid
        toy_rx(2,3,cfi,payload,pci=pci,sf=5,nrb=7,start=start,rv=rv,
               rb=100,offset=offset,agg=agg,three=True).tofile(p)
        r=run(native,'rf',p,offset,pci,5,2,1/6,100)
        assert r['assigned']==84 and r['grants'] and 700<r['bins']<1000,r
        if not delta:
            assert r['status']==9 and r['visible']==0 and r['side']==side,r
            assert not r['payload']
        else:
            assert r['status']==0 and r['visible']==84 and r['side']==0,r
            assert bytes.fromhex(r['payload'])==payload


@pytest.mark.parametrize('mode,start,lo',[
    ('edgeAuto',0,2647),('edgeAuto',93,2653),
    ('edgeLow',0,2647),('edgeHigh',93,2653),('edgeCenter',0,2650)])
def test_rescan_after_retune(path_test,native,tmp_path,mode,start,lo):
    pci=127
    ref=run(native,'rf',FIXTURES/'sib1-raw.u32',947864.7,284,5)
    b=E.BCCH_DL_SCH_Message
    b.from_uper(bytes.fromhex(ref['payload']))
    d=b.get_val()
    sib1=d['message'][1][1]
    sib1['freqBandIndicator']=7
    sib1['schedulingInfoList'][1]['sib-MappingInfo']=['sibType5']
    b.set_val(d)
    word=b.to_uper().ljust(37,b'\0')
    mid=-200000
    shifted=mid+(2650-lo)*1000000
    auto=mode=='edgeAuto'
    for i,frame in [(0,0),(1,50),(2,100),(4,202)]:
        offset=mid if i<2 or (i==2 and auto) else shifted
        pbch_raw(pci,frame,100,offset).tofile(tmp_path/f'{i}.u32')
    for num,offset in [(3,mid if auto else shifted),(5,shifted)]:
        toy_rx(1,3,2,word,pci=pci,sf=5,nrb=7,start=start,rb=100,
               offset=offset,agg=8).tofile(tmp_path/f'{num}.u32')
    r=json.loads(subprocess.check_output([str(path_test),'65535',mode],
                 text=True,cwd=tmp_path,timeout=20))
    if mode=='edgeCenter':
        assert r==[4,1,0,0,1,0,0,2650,0,0],r
    else:
        # Valid SIB1 without UTC must not set the clock. Check next discovery LO.
        assert r==[6 if auto else 4,1,1,1,int(auto),1,lo,2650,0,0],r


@pytest.mark.parametrize('start,lo',[(0,2647),(93,2653)])
def test_rescan_time_window(path_test,native,tmp_path,start,lo):
    # The control block is near the middle. SIB16 alone requires a retune.
    # No time should be taken from the first, erased transport block.
    from test_clock16 import sib16
    from test_decoder import encode, PROOF
    pci=127
    ref=run(native,'rf',FIXTURES/'sib1-raw.u32',947864.7,284,5)
    b=E.BCCH_DL_SCH_Message
    b.from_uper(bytes.fromhex(ref['payload']))
    d=b.get_val()
    sib1=d['message'][1][1]
    sib1['freqBandIndicator']=7
    sib1['schedulingInfoList'][1]['sib-MappingInfo']=['sibType5','sibType16-v1130']
    b.set_val(d)
    word=b.to_uper().ljust(37,b'\0')
    mid=-200000
    shifted=mid+(2650-lo)*1000000
    for i,frame in [(0,0),(1,50),(2,100),(4,202),(6,308)]:
        pbch_raw(pci,frame,100,mid if i<6 else shifted).tofile(tmp_path/f'{i}.u32')
    toy_rx(1,3,2,word,pci=pci,sf=5,nrb=7,start=30,rb=100,
           offset=mid,agg=8).tofile(tmp_path/'3.u32')
    for num,offset in [(5,mid),(7,shifted)]:
        # Distinct timestamps prevent passing by recycling the first block.
        payload=encode([sib16(PROOF['ticks']+252495360900-(128 if num==5 else 0),7)]).ljust(18,b'\0')
        toy_rx(1,3,2,payload,pci=pci,sf=0,nrb=7,start=start,rb=100,
               offset=offset,agg=8).tofile(tmp_path/f'{num}.u32')
    r=json.loads(subprocess.check_output([str(path_test),'65535','edgeTime'],
                 text=True,cwd=tmp_path,timeout=20))
    assert r[:9]==[8,1,1,0,1,1,lo,lo,1],r
    assert abs(r[9]-PROOF['unix_us']-377992)<10
