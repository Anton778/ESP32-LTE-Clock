# SPDX-License-Identifier: GPL-3.0-only
"""In-memory RX test vectors only: one isolated subframe, no RF/BS attachment."""
import numpy as np
from scipy.signal import resample_poly
import pytest
from test_decoder import run,native,trellis,crc16,convolutional_map,turbo_encode,rate_matching_turbo,encode,PROOF
from test_clock16 import sib16,get
from vendor.estevez_lte import c_seq
from lte_downlink import PERM

# 2026-12-28. Add isolated SISO cases and reserve central PBCH/sync bins.
def toy_rx(ports,groups,cfi,encoded_rrc,pci=127,sf=2,nrb=6,start=19,rv=0,
           rb=50,offset=1e6,mode='localized',gap2=False,agg=4,three=False,tdd=False):
    # Deterministic baseband unit test for PDCCH/PDSCH, not a radio simulation of a site.
    width=12*rb
    grid=np.zeros((14,width),complex)
    channels=np.array([1+.1j,-.3+.7j,.5+.25j,-.2-.35j])
    def qpsk(a):
        s=(1-2*np.asarray(a,float))
        return (s[::2]+1j*s[1::2])/np.sqrt(2)
    # Reference signals in a flat propagation channel.
    for p in range(ports):
        for slot in (0,1):
            ns=2*sf+slot
            for l in ([0,4] if p<2 else [1]):
                shift=((3*((l==4)+p) if p<2 else 3*(slot+p-2))+pci)%6
                seq=qpsk(c_seq(1024*(7*(ns+1)+l+1)*(2*pci+1)+2*pci+1,440))
                grid[7*slot+l,shift::6]=seq[110-rb:110+rb]*channels[p]
    def symbols(re,bits,seed):
        z=qpsk(np.array(bits)^c_seq(seed,len(bits)))
        if ports==1:
            for coord,value in zip(re,z):
                grid[coord]=channels[0]*value
            return
        for k in range(0,len(z),2):
            a,b=(0,1) if ports==2 else ((0,2) if k%4==0 else (1,3))
            u,v=z[k:k+2]
            grid[re[k]]=(channels[a]*u-channels[b]*v.conjugate())/np.sqrt(2)
            grid[re[k+1]]=(channels[a]*v+channels[b]*u.conjugate())/np.sqrt(2)
    # Control region. Build lists in physical order, then apply interleaving.
    pcfich={(pci+rb*i//2)%(rb*2) for i in range(4)}
    free=sorted(set(range(rb*2))-pcfich)
    phich={free[(pci+j+(k*len(free))//3)%len(free)] for k in range(3) for j in range(groups)}
    regs=[]
    for l in range(cfi):
        length=6 if (l==0 or (l==1 and ports==4)) else 4
        for regstart in range(0,width,length):
            if l==0 and regstart//6 in pcfich|phich:continue
            reg=[(l,k) for k in range(regstart,regstart+length) if length==4 or (k-pci)%3]
            assert len(reg)==4
            regs.append((regstart,l,reg))
    regs=[reg for _,_,reg in sorted(regs)]
    idx=np.arange(len(regs))
    mapped=np.pad(idx,((-len(regs))%32,0),constant_values=-1).reshape(-1,32)[:,PERM].T.flatten()
    order=np.argsort(np.roll(mapped[mapped>=0],-pci))
    re=[xy for j in order[:agg*9] for xy in regs[j]]
    sizes=[32,56,72,104,120,144,176,224,256,296,328,376,440,488]
    compact=(mode=='1C')
    if mode=='localized':
        used=[set(range(start,start+nrb))]*2
    else:
        # Fill the four-column interleaver literally, independently of
        # the decoder's algebraic inverse. TS 36.211 6.2.3.2.
        gap=({50:9,75:16,100:16} if gap2 else {6:3,15:8,25:12,50:27,75:32,100:48})[rb]
        unit=2*min(gap,rb-gap)
        p=1 if rb<=10 else 2 if rb<=26 else 3 if rb<=63 else 4
        rows=int(np.ceil(unit/(4*p)))*p
        matrix=np.empty((rows,4),int)
        matrix.fill(-1)
        iterator=iter(range(unit))
        for i in range(rows):
            for j in range(4):
                if j%2==0 or i<rows-(4*rows-unit)//2:
                    matrix[i,j]=next(iterator)
        order=[v for v in matrix.T.ravel() if v!=-1]
        used=[set(),set()]
        for v in range(start,start+nrb):
            for slot in (0,1):
                q=(order.index(v%unit)+slot*(unit//2))%unit
                used[slot].add(v//unit*unit+(0 if q<unit//2 else gap)+q%(unit//2))
    def riv(n,k,z):
        return (z-1)*n+k if z-1<=n//2 else (n+1-z)*n+(n-1-k)
    if compact:
        tbs=[40,56,72,120,136,144,176,208,224,256,280,296,328,336,392,488]
        nbits={6:8,15:10,25:12,50:13,75:14,100:15}[rb]
        prefix=str(int(gap2)) if rb>=50 else ''
        step=2 if rb<50 else 4
        value=riv((rb//unit)*unit//step,start//step,nrb//step)
        msg=prefix+format(value,'0%db'%(nbits-len(prefix)-5))+format(tbs.index(8*len(encoded_rrc)),'05b')
    else:
        size={6:21,15:22,25:25,50:27,75:27,100:28}[rb]
        if tdd:size={6:23,15:25,25:27,50:29,75:30,100:31}[rb]
        if three:sizes=[56,88,144,176,208,224,256,328,392,456]
        index=sizes.index(8*len(encoded_rrc))
        width_riv=int(np.ceil(np.log2(rb*(rb+1)/2)))
        msg='1'+str(int(mode!='localized'))+format(riv(rb,start,nrb),'0%db'%width_riv)
        msg+=format(index,'05b')+('0000' if tdd else '000')+str(int(gap2))+format(rv,'02b')+'0'+str(int(three))
        msg=msg.ljust(size,'0')
        assert len(msg)==size
    dci=np.array(list(map(int,msg)))
    dci=np.r_[dci,crc16(dci)^1]
    state=int(''.join(map(str,dci[-6:])),2)
    values=[]
    for b in dci:
        values.append(trellis()[state,b]);state=(2*state+b)%64
    c=np.array(values).T.flatten()[convolutional_map(len(dci))]
    symbols(re,np.resize(c,agg*72),sf*512+pci)
    re=[(l,k) for l in range(cfi,14) for k in range(width) if k//12 in used[l//7] and not grid[l,k]]
    if sf in (0,5):
        reserved = [5,6,7,8,9,10] if sf==0 else [5,6]
        if tdd:reserved=[7,8,9,10,13] if sf==0 else [13]
        re=[(l,k) for l,k in re if l not in reserved or not width//2-36<=k<width//2+36]
    encoded=np.array(turbo_encode(encoded_rrc))
    b=[encoded[i,j] for i,j in rate_matching_turbo(encoded.shape[1],2*len(re),rv)]
    symbols(re,b,65535*16384+sf*512+pci)
    # Include CP and a small amount of noise and decimate at the input rate.
    time=[]
    # Construct at 30.72 MS/s, then sample at the radio's actual 16 MS/s.
    # This includes the edge energy of a 100-RB carrier before filtering.
    for l,row in enumerate(grid):
        x=np.fft.ifft(np.r_[0,row[width//2:],np.zeros(2047-width),row[:width//2]])
        time.extend(x[-(144 if l%7 else 160):]);time.extend(x)
    y=np.pad(time,(240,490))
    y*=np.exp(2j*np.pi*offset*np.arange(len(y))/30.72e6)
    x=resample_poly(y,25,48)[:16380]
    x*=220/max(abs(x))
    rng=np.random.default_rng(749564)
    x+=.4*(rng.standard_normal(len(x))+1j*rng.standard_normal(len(x)))
    i=np.rint(x.real).astype('i4')&1023
    q=np.rint(x.imag).astype('i4')&1023
    return ((i<<10)|q).astype('<u4')

@pytest.mark.parametrize('ports,ng,groups,cfi',[(2,1,7,3),(4,1,7,3),(2,2,13,2),(4,1/6,2,1),(2,.5,4,1),(4,.5,4,2)])
def test_rx_profile(tmp_path,native,ports,ng,groups,cfi):
    p=tmp_path/'rx.u32'
    payload=encode([sib16(PROOF['ticks']+252495360900,7)]).ljust(13,b'\0')
    toy_rx(ports,groups,cfi,payload).tofile(p)
    r=run(native,'rf',p,1000000,127,2,ports,ng)
    assert r['status']==0 and bytes.fromhex(r['payload'])==payload, r
    assert get(native,tmp_path,'rrc16',bytes.fromhex(r['payload']))==[0,PROOF['unix_us']]
