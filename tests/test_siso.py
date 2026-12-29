# SPDX-License-Identifier: GPL-3.0-only
"""Isolated baseband replays for SISO. No device I/O or live clock."""
import pytest
from test_decoder import run, native, encode, FIXTURES, PROOF, NO_TIME
from test_clock16 import sib16, get, E
from test_profiles import toy_rx

def rx(native,tmp_path,word,pci,cfi,sf,nrb,rv=0,start=19,ports=1,expected_ports=None):
    raw=toy_rx(ports,2,cfi,word,pci=pci,sf=sf,nrb=nrb,start=start,rv=rv)
    p=tmp_path/'siso.u32'
    raw.tofile(p)
    return run(native,'rf',p,1000000,pci,sf,expected_ports or ports,1/6)

@pytest.mark.parametrize('pci,cfi,nrb,has16,has8',[
 (357,2,7,True,False), (104,3,7,False,True),
 (357,3,6,False,False), (104,1,6,True,True)])
def test_siso_sib1_schedule(native,tmp_path,pci,cfi,nrb,has16,has8):
    # Reuse a known ASN.1 structure only. Scheduling here is synthetic.
    ref=run(native,'rf',FIXTURES/'sib1-raw.u32',947864.7,284,5)
    b=E.BCCH_DL_SCH_Message
    b.from_uper(bytes.fromhex(ref['payload']))
    d=b.get_val()
    sib1=d['message'][1][1]
    sib1['freqBandIndicator']=1
    sib1['schedulingInfoList'][1]['sib-MappingInfo']=['sibType5']+(['sibType8'] if has8 else [])+(['sibType16-v1130'] if has16 else [])
    b.set_val(d)
    payload=b.to_uper().ljust(37,b'\0')
    assert len(payload)==37
    r=rx(native,tmp_path,payload,pci,cfi,5,nrb)
    assert r['status']==0 and bytes.fromhex(r['payload'])==payload,r
    assert get(native,tmp_path,'schedule',bytes.fromhex(r['payload']))[:3]==[0 if has8 or has16 else NO_TIME,has8,has16]

@pytest.mark.parametrize('pci,cfi,nrb,rv',[(357,1,5,0),(357,2,7,1),(104,3,5,2),(104,2,6,3)])
def test_siso_time16(native,tmp_path,pci,cfi,nrb,rv):
    payload=encode([sib16(PROOF['ticks']+252495360900,7)]).ljust(13,b'\0')
    r=rx(native,tmp_path,payload,pci,cfi,2,nrb,rv)
    assert r['status']==0 and bytes.fromhex(r['payload'])==payload,r
    assert get(native,tmp_path,'rrc16',bytes.fromhex(r['payload']))==[0,PROOF['unix_us']]

@pytest.mark.parametrize('pci,cfi',[(357,3),(104,2)])
def test_siso_time8_in_subframe_zero(native,tmp_path,pci,cfi):
    payload=bytes.fromhex(PROOF['payload_hex'])
    r=rx(native,tmp_path,payload,pci,cfi,0,9,start=16)
    assert r['status']==0 and r['payload']==PROOF['payload_hex'],r
    assert r['unix_us']==PROOF['unix_us']

@pytest.mark.parametrize('ports',[2,4])
def test_multichannel_reg_zero_modulo_three(native,tmp_path,ports):
    payload=encode([sib16(PROOF['ticks']+252495360900,7)]).ljust(13,b'\0')
    r=rx(native,tmp_path,payload,357,3,2,6,ports=ports)
    assert r['status']==0 and bytes.fromhex(r['payload'])==payload,r

def test_wrong_profile_never_reports_time(native,tmp_path):
    payload=bytes.fromhex(PROOF['payload_hex'])
    r=rx(native,tmp_path,payload,357,2,2,9,expected_ports=2)
    assert r['status']!=0 and r['unix_us']==0

@pytest.mark.parametrize('command,expected',[
    ('F 2130000 357',[1,21300,357]),('F 2130000 104',[1,21300,104]),
    ('F 2130000 0',[1,21300,0]),('F 2130000 503',[1,21300,503]),
    ('F 2130000',[1,21300,65535]),('AUTO',[1,0,65535]),
    ('F 2130000 504',[0,21200,17]),('F 2130000 -1',[0,21200,17]),
    ('F 2130050 104',[0,21200,17]),('F 2130000 1x',[0,21200,17]),
    ('F 2130000 ',[0,21200,17]),('F 2180000 01x',[0,21200,17]),
    ('F 1250000',[0,21200,17])])
def test_command_filter(native,command,expected):
    assert run(native,'filter',command)==expected

def test_filter_current_capture(native):
    p=FIXTURES/'mib-raw.u32'
    good=run(native,'discover',p,1000000,65535,0,0,284)
    assert good['found'] and good['pci']==284 and good['mib']
    for other in (357,104,500,504):
        wrong=run(native,'discover',p,1000000,65535,0,0,other)
        assert not wrong['mib']
        assert not wrong['found'] or wrong['pci']==other

def pbch_raw(pci,sfn,rb=50,offset=1e6,tdd=False,half=0,shift=0):
    """Isolate a PBCH observation with no attachment and no time-bearing SI."""
    from lte_sync_sequences import pss,sss,symbol
    from test_decoder import crc16,trellis,convolutional_map
    from vendor.estevez_lte import c_seq
    from scipy.signal import resample_poly
    import numpy as np
    # Select bandwidth, PHICH normal, Ng=1/6 and no indication in the reserved bits.
    info=np.array(list(map(int,format([6,15,25,50,75,100].index(rb),'03b')+'000'+format(sfn//4,'08b')+'0'*10)))
    v=np.r_[info,crc16(info)]  # One-port PBCH mask is all zero.
    st=int(''.join(map(str,v[-6:])),2)
    encoded=[]
    for bit in v:
        encoded.append(trellis()[st,bit])
        st=(st*2+bit)%64
    c=np.array(encoded).T.flatten()[convolutional_map(len(v))]
    def qpsk(a):
        s=1-2*np.asarray(a,float)
        return (s[::2]+1j*s[1::2])/np.sqrt(2)
    skip=(sfn%4)*480
    z=qpsk(np.resize(c,480)^c_seq(pci,1920)[skip:skip+480])
    grid=np.zeros((4,72),complex)
    m=np.ones((4,72),bool)
    m[:2,pci%3::3]=False
    grid[m]=z
    pilots=qpsk(c_seq(1024*15*(2*pci+1)+2*pci+1,440))
    grid[0,pci%6::6]=pilots[104:116]
    y=np.zeros(1966,complex)
    # At t=0 the TDD replay is 400us (768 samples) into the subframe,
    # minus a 21-sample pre-roll. pss is in DwPTS of the NEXT subframe.
    origin=21-(768 if tdd else 0)+shift
    for idx,seq in [(origin+(1792 if tdd else 695),sss(pci//3,pci%3,half)),
                    (origin+(2204 if tdd else 832),pss(pci%3))]:
        y[idx:idx+128]=symbol(seq)
        y[idx-9:idx]=symbol(seq)[-9:]
    for l,row in enumerate(grid):
        x=np.fft.ifft(np.r_[0,row[36:],np.zeros(55),row[:36]])
        if half or origin+970<10:continue
        j=origin+970+137*l
        cp=9 if l else 10
        y[j-cp:j]=x[-cp:]
        y[j:j+128]=x
    x=resample_poly(y,25,3)[:16380]
    x*=220/max(abs(x))*np.exp(2j*np.pi*offset*np.arange(len(x))/16e6)
    rng=np.random.default_rng(sfn)
    x+=.5*(rng.standard_normal(len(x))+1j*rng.standard_normal(len(x)))
    i=np.rint(x.real).astype('i4')&1023
    q=np.rint(x.imag).astype('i4')&1023
    return ((i<<10)|q).astype('<u4')

@pytest.mark.parametrize('pci,sfn',[(357,108),(104,517),(357,622),(104,931)])
def test_single_port_mib_crc_and_sfn(native,tmp_path,pci,sfn):
    p=tmp_path/'pbch.u32'
    pbch_raw(pci,sfn).tofile(p)
    for args in [(),(0,pci)]:
        out=run(native,'discover',p,1000000,65535,0,*args)
        assert out['found'] and out['mib'],out
        assert (out['pci'],out['nrb'],out['ports'],out['sfn'])==(pci,50,1,sfn)
        assert out['ng']==pytest.approx(1/6)

@pytest.fixture(scope='module')
def path_test(tmp_path_factory):
    from pathlib import Path
    import shutil,subprocess,sys
    if not sys.platform.startswith("linux") or not shutil.which("g++"):
        pytest.skip("Mock radio replay requires Linux and g++")
    root=Path(__file__).resolve().parents[1]
    exe=tmp_path_factory.mktemp('host-clock')/'clock-mock'
    subprocess.run(['g++','-std=c++14','-O2','-Wall','-Wextra','-Isrc','-Itests/mock',
                    'tests/mock/path.cpp','src/Esp32LteClock.cpp','src/LteRfDecoder.cpp',
                    'src/LteTimeDecoder.cpp','-o',str(exe)],cwd=root,check=True)
    return exe

@pytest.mark.parametrize('pci,source,auto',[(357,16,False),(104,8,True),(357,0,True)])
def test_mock_radio_to_clock(path_test,native,tmp_path,pci,source,auto):
    # The mock deliberately uses a virtual clock. Its system-time setter is a stub.
    import json,subprocess
    for i,frame in [(0,0),(1,50),(2,100),(4,202)]:
        pbch_raw(pci,frame).tofile(tmp_path/f'{i}.u32')
    ref=run(native,'rf',FIXTURES/'sib1-raw.u32',947864.7,284,5)
    b=E.BCCH_DL_SCH_Message
    b.from_uper(bytes.fromhex(ref['payload']))
    d=b.get_val()
    sib1=d['message'][1][1]
    sib1['freqBandIndicator']=1
    sib1['schedulingInfoList'][1]['sib-MappingInfo']=['sibType5']+{0:[],8:['sibType8'],16:['sibType16-v1130']}[source]
    b.set_val(d)
    toy_rx(1,2,2,b.to_uper().ljust(37,b'\0'),pci=pci,sf=5,nrb=7).tofile(tmp_path/'3.u32')
    if source:
        payload=(encode([sib16(PROOF['ticks']+252495360900,7)]).ljust(13,b'\0') if source==16
                 else bytes.fromhex(PROOF['payload_hex']))
        toy_rx(1,2,3,payload,pci=pci,sf=0,nrb=9,start=16).tofile(tmp_path/'5.u32')
    out=json.loads(subprocess.check_output([str(path_test),str(65535 if auto else pci)],
                                            text=True,cwd=tmp_path,timeout=15))
    assert out[:9]==[int(bool(source)),6 if source else 4,1,1,int(not source),pci,1,1,source],out
    if source:
        assert out[9]==PROOF['unix_us']
        assert abs(out[10]-PROOF['unix_us']-377992)<10
    else:
        assert out[9:]==[0,0]
