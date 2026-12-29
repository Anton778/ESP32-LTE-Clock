# SPDX-License-Identifier: GPL-3.0-only
"""Synthetic receive-only B38 baseband replays. No live time or RF transmission."""
import json
import subprocess
import pytest
from test_decoder import run,native,encode,FIXTURES,PROOF,NO_TIME
from test_clock16 import sib16,get,E
from test_profiles import toy_rx
from test_siso import pbch_raw,path_test

def make_schedule(native, assignment, clock=True):
    ref=run(native,'rf',FIXTURES/'sib1-raw.u32',947864.7,284,5)
    b=E.BCCH_DL_SCH_Message
    b.from_uper(bytes.fromhex(ref['payload']))
    d=b.get_val()
    s=d['message'][1][1]
    s['freqBandIndicator']=38
    s['tdd-Config']={'subframeAssignment':'sa%d'%assignment, 'specialSubframePatterns':'ssp7'}
    s['schedulingInfoList'][1]['sib-MappingInfo']=['sibType5']+(['sibType16-v1130'] if clock else [])
    b.set_val(d)
    return b.to_uper().ljust(37,b'\0')

@pytest.mark.parametrize('half,shift',[(0,0),(5,0),(0,-500)])
@pytest.mark.parametrize('cfo',[-64000,-27123,-20500,0,24000,55800])
def test_sync_and_pbch(native,tmp_path,half,shift,cfo):
    path=tmp_path/'rx.u32'
    pbch_raw(471,1019,100,cfo,True,half,shift).tofile(path)
    r=run(native,'tdd',path,0,65535,0)
    assert r['found'] and r['pci']==471 and r['sf']==half,r
    assert abs(r['cfo']-cfo)<400,r
    assert abs(r['frame_offset_us']-(21+shift)/1.92+400+1000*half)<1
    assert r['mib']==(half==0 and shift==0),r
    if r['mib']:assert r['sfn']==1019 and r['nrb']==100

@pytest.mark.parametrize('rb',[25,50,75,100])
@pytest.mark.parametrize('mode',['localized','1C','distributed'])
@pytest.mark.parametrize('config,mi',[(2,0),(6,1),(0,2)])
def test_tdd_sib1(native,tmp_path,rb,mode,config,mi):
    path=tmp_path/'sib1.u32'
    block=make_schedule(native,config)
    groups=mi*((rb+47)//48)
    first=(rb//2-4 if mode=='localized' else 4)
    toy_rx(2,groups,2,block,pci=471,sf=5,nrb=8,start=first,rv=3,rb=rb,offset=0,
           mode=mode,tdd=True).tofile(path)
    r=run(native,'tdd',path,0,471,5,2,1/6,rb)
    assert r['status']==0 and bytes.fromhex(r['payload'])==block,r
    assert get(native,tmp_path,'schedule',block)[:3]==[0,0,1]
    assert run(native,'metadata',tmp_path/'input.bin',26050)[3]==38100

@pytest.mark.parametrize('cfg,sf,mi',[(0,0,2),(1,4,1),(2,3,1),(3,5,0),(4,7,0),(5,8,1),(6,9,1)])
def test_tdd_time_known_config(native,tmp_path,cfg,sf,mi):
    word=encode([sib16(PROOF['ticks']+252495360900,7)]).ljust(18,b'\0')
    path=tmp_path/'si.u32'
    toy_rx(4,mi*7,3,word,pci=471,sf=sf,nrb=8,start=21,rv=2,rb=50,offset=0,
           mode='localized',tdd=True).tofile(path)
    r=run(native,'tdd',path,0,471,sf,4,1,50,cfg)
    assert r['status']==0 and bytes.fromhex(r['payload'])==word,r
    assert get(native,tmp_path,'rrc16',word)==[0,PROOF['unix_us']]
    for blocked in (1,2):assert run(native,'tdd',path,0,471,blocked,4,1,50,cfg)['status']!=0

@pytest.mark.parametrize('cfg,clock',[(0,True),(2,True),(6,True),(2,False)])
def test_b38_boot_to_utc(path_test,native,tmp_path,cfg,clock):
    pci=471
    for i,frame in [(0,0),(1,50),(2,100),(4,202)]:
        pbch_raw(pci,frame,100,-26110,True).tofile(tmp_path/f'{i}.u32')
    si1=make_schedule(native,cfg,clock)
    if not clock:assert get(native,tmp_path,'schedule',si1)[0]==NO_TIME
    payload=encode([sib16(PROOF['ticks']+252495360900,7)]).ljust(18,b'\0')
    for num,sf,word in [(3,5,si1),(5,0,payload)]:
        toy_rx(1,3*{0:2,2:0,6:1}[cfg],2,word,pci=pci,sf=sf,
               nrb=8,start=46,rb=100,offset=-26110,rv=2,tdd=True).tofile(tmp_path/f'{num}.u32')
    out=json.loads(subprocess.check_output([str(path_test),'65535','tdd'],
                                            text=True,cwd=tmp_path,timeout=20))
    assert out[:9]==[int(clock),6 if clock else 4,1,1,int(not clock),pci,1,1,16 if clock else 0],out
    if clock:
        assert out[9]==PROOF['unix_us']
        assert abs(out[10]-PROOF['unix_us']-377992)<10
    else:assert out[-1]==0
