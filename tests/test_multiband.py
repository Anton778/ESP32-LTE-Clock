# SPDX-License-Identifier: GPL-3.0-only
"""Isolated, deterministic baseband tests. No antenna or RF transmission."""
import pytest
from test_decoder import run,native,encode,FIXTURES,PROOF
from test_clock16 import sib16,get,E
from test_profiles import toy_rx

@pytest.mark.parametrize('rb',[6,15,25,50,75,100])
@pytest.mark.parametrize('ports',[1,2,4])
@pytest.mark.parametrize('mode',['localized','distributed','1C'])
def test_si_across_bandwidths(native,tmp_path,rb,ports,mode):
    ref=run(native,'rf',FIXTURES/'sib1-raw.u32',947864.7,284,5)
    b=E.BCCH_DL_SCH_Message
    b.from_uper(bytes.fromhex(ref['payload']))
    d=b.get_val()
    s=d['message'][1][1]
    s['freqBandIndicator']=3
    s['schedulingInfoList'][1]['sib-MappingInfo']=['sibType8','sibType16-v1130']
    b.set_val(d)
    payload=b.to_uper().ljust(37,b'\0')
    offset=500000 if rb>=75 else 1000000
    pci=180 if rb==75 else 25
    size=6 if rb==6 else 8
    first=0 if rb==6 else (rb//2-4 if mode=='localized' else 4)
    if mode=='1C' and rb==6:first=0
    raw=toy_rx(ports,(rb+47)//48,4 if rb==6 else 3,payload,pci=pci,sf=5,nrb=size,start=first,rv=2,
               rb=rb,offset=offset,mode=mode,agg=4)
    path=tmp_path/'rx.u32'
    raw.tofile(path)
    r=run(native,'rf',path,offset,pci,5,ports,1/6,rb)
    assert r['status']==0 and bytes.fromhex(r['payload'])==payload,r
    assert get(native,tmp_path,'schedule',bytes.fromhex(r['payload']))[:3]==[0,1,1]

@pytest.mark.parametrize('rb',[6,15,25,50,75,100])
@pytest.mark.parametrize('mode',['localized','1C'])
def test_time_across_bandwidths(native,tmp_path,rb,mode):
    payload=encode([sib16(PROOF['ticks']+252495360900,7)]).ljust(18,b'\0')
    offset=-500000 if rb>=75 else 1000000
    size=4 if rb<50 else 8
    first=0 if rb==6 else (rb//2-2 if mode=='localized' else 4)
    raw=toy_rx(2,(rb+7)//8,4 if rb==6 else 2,payload,pci=247,sf=2,nrb=size,
               start=first,rv=1,rb=rb,offset=offset,mode=mode,
               gap2=mode=='1C' and rb>=50,agg=4 if rb<=15 else 8)
    path=tmp_path/'rx.u32'
    raw.tofile(path)
    r=run(native,'rf',path,offset,247,2,2,1,rb)
    assert r['status']==0 and bytes.fromhex(r['payload'])==payload,r
    assert get(native,tmp_path,'rrc16',bytes.fromhex(r['payload']))==[0,PROOF['unix_us']]

from test_siso import pbch_raw,path_test

@pytest.mark.parametrize('rb',[6,15,25,50,75,100])
def test_mib_all_sizes(native,tmp_path,rb):
    p=tmp_path/'pbch.u32'
    pbch_raw(180,515,rb,500000).tofile(p)
    v=run(native,'discover',p,500000,65535,0)
    assert (v['pci'],v['sfn'],v['nrb'],v['mib'])==(180,515,rb,True),v

@pytest.mark.parametrize('rb',[6,15,25,50,75,100])
def test_full_receiver_across_sizes(path_test,native,tmp_path,rb):
    import json,subprocess
    pci=180
    for i,frame in [(0,0),(1,50),(2,100),(4,202)]:
        pbch_raw(pci,frame,rb,500000).tofile(tmp_path/f'{i}.u32')
    ref=run(native,'rf',FIXTURES/'sib1-raw.u32',947864.7,284,5)
    b=E.BCCH_DL_SCH_Message
    b.from_uper(bytes.fromhex(ref['payload']))
    d=b.get_val()
    sib1=d['message'][1][1]
    sib1['freqBandIndicator']=3
    sib1['schedulingInfoList'][1]['sib-MappingInfo']=['sibType5','sibType16-v1130']
    b.set_val(d)
    si1=b.to_uper().ljust(37,b'\0')  # pycrate reuses its global ASN.1 object
    payload=encode([sib16(PROOF['ticks']+252495360900,7)]).ljust(18,b'\0')
    for num,sf,word in [(3,5,si1),(5,0,payload)]:
        toy_rx(1,(rb+47)//48,4 if rb==6 else 3,word,pci=pci,sf=sf,
               nrb=6 if rb==6 else 8,start=0 if rb==6 else 4,mode='1C',
               rb=rb,offset=500000,rv=2).tofile(tmp_path/f'{num}.u32')
    out=json.loads(subprocess.check_output([str(path_test),'65535','wide'],
                                            text=True,cwd=tmp_path,timeout=20))
    assert out[:9]==[1,6,1,1,0,pci,1,1,16],out
    assert out[9]==PROOF['unix_us']
    assert abs(out[10]-PROOF['unix_us']-377992)<10

def test_full_log_and_metadata(native,tmp_path):
    from decode_log import decode_line
    ref=run(native,'rf',FIXTURES/'sib1-raw.u32',947864.7,284,5)
    line='19:03:41.352 -> [BCCH] kHz=2130000 PCI=284 SFN=99 sf=5 SI=0 HEX='+ref['payload']
    import json
    record=decode_line(line)
    assert record==decode_line(json.dumps({'line':line,'observer_elapsed_s':1.2}))
    assert decode_line(json.dumps({'line':'[SCAN]'})) is None
    s=record['message']['message'][1][1]
    assert record['PCI']==284 and s['cellAccessRelatedInfo']['cellIdentity'][0]==45012513
    assert decode_line('[SI_FAIL]') is None
    b=E.BCCH_DL_SCH_Message
    s['freqBandIndicator']=3
    nets=s['cellAccessRelatedInfo']['plmn-IdentityList']
    nets.append({'plmn-Identity':{'mnc':[0,1]},'cellReservedForOperatorUse':'reserved'})
    b.set_val(record['message'])
    f=tmp_path/'m.bin'
    f.write_bytes(b.to_uper())
    r=run(native,'metadata',f,18725)
    assert r==[0,44825,45012513,1875,3,5,-126,2,0,1,1,[311,480,3,0],[311,1,2,1]],r
    p=decode_line('[BCCH] kHz=2120000 PCI=25 SFN=0 sf=0 SI=2 HEX='+PROOF['payload_hex'])
    assert p['message']['message'][1][0]=='systemInformation'
