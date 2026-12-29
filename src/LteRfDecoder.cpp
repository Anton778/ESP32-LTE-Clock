// SPDX-License-Identifier: GPL-3.0-only
// Modified 2026-12-27: SIB16 scheduling, 2/4-port SI, normal PHICH group selection.
// Portable local DSP port of experiments/satellite/lte_{sync,pbch,downlink,window_read}.py.
// Initial supported downlink profile is deliberately bounded; no UE traffic.
// 2026-12-28. Single-port PDCCH/PDSCH, LTE group order, PCI filtering.
#include "LteRfDecoder.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <new>
#if defined(ARDUINO_ARCH_ESP32)
#include "esp_heap_caps.h"
#endif

namespace esp32_lte_time {
namespace {
constexpr double Pi = 3.14159265358979323846;
constexpr float Sqrt2 = 1.4142135623730951f;
#include "LteRfFir.inc"
Complex phase(double angle) { return {float(std::cos(angle)),float(std::sin(angle))}; }
Complex interpolate(Complex a, Complex b, float f) { return a + (b-a)*f; }
Complex signedIq(uint32_t w) {
  int i = (w >> 10) & 1023, q = w & 1023;
  return {float(i >= 512 ? i-1024 : i), float(q >= 512 ? q-1024 : q)};
}
void fft(Complex* x, unsigned n, bool inverse = false) {
  for (unsigned i=1,j=0; i<n; ++i) {
    unsigned bit=n>>1;
    for (; j&bit; bit>>=1) j^=bit;
    j^=bit;
    if (i<j) std::swap(x[i],x[j]);
  }
  for (unsigned length=2; length<=n; length<<=1) {
    Complex step=phase((inverse ? 2 : -2)*Pi/length);
    for (unsigned i=0; i<n; i+=length) {
      Complex w{1,0};
      for (unsigned j=0; j<length/2; ++j) {
        Complex a=x[i+j], b=x[i+j+length/2]*w;
        x[i+j]=a+b; x[i+j+length/2]=a-b; w=w*step;
      }
    }
  }
  if (inverse) for (unsigned i=0; i<n; ++i) x[i]=x[i]/float(n);
}
struct Gold {
  uint32_t x=1,y;
  explicit Gold(uint32_t seed) : y(seed) { for (unsigned i=0;i<1600;++i) bit(); }
  unsigned bit() {
    unsigned value=(x^y)&1;
    x=(((x^(x>>3))&1)<<30)|(x>>1);
    y=(((y^(y>>1)^(y>>2)^(y>>3))&1)<<30)|(y>>1);
    return value;
  }
  float sign() { return bit() ? -1.f : 1.f; }
};
void pss(unsigned nid2, Complex* sequence) {
  const unsigned roots[3]={25,29,34};
  for (unsigned j=0;j<62;++j) {
    unsigned n=j+(j>=31);
    sequence[j]=phase(-Pi*roots[nid2]*n*(n+1)/63);
  }
}
void sss(unsigned pci, unsigned half, float* sequence) {
  int x[3][31]={};
  const unsigned taps[3]={5,9,23};
  for (unsigned a=0;a<3;++a) {
    x[a][4]=1;
    for (unsigned n=0;n<26;++n) {
      unsigned b=0;
      for (unsigned t=0;t<5;++t) if ((taps[a]>>t)&1) b^=x[a][n+t];
      x[a][n+5]=b;
    }
    for (int& v:x[a]) v=1-2*v;
  }
  unsigned nid1=pci/3,nid2=pci%3,qp=nid1/30,q=(nid1+qp*(qp+1)/2)/30;
  unsigned mp=nid1+q*(q+1)/2,m0=mp%31,m1=(m0+mp/31+1)%31;
  unsigned a=half ? m1:m0,b=half ? m0:m1;
  for (unsigned n=0;n<31;++n) {
    sequence[2*n]=float(x[0][(n+a)%31]*x[1][(n+nid2)%31]);
    sequence[2*n+1]=float(x[0][(n+b)%31]*x[1][(n+nid2+3)%31]*x[2][(n+a%8)%31]);
  }
}
unsigned syncBin(unsigned j) { return j<31 ? 97+j : j-30; }
float median(float* x, size_t n) {
  if (!n) return 1e-12f;
  std::nth_element(x,x+n/2,x+n);
  float result=x[n/2];
  if (!(n&1)) result=(result+*std::max_element(x,x+n/2))*.5f;
  return std::max(result,1e-12f);
}
unsigned readBits(const uint8_t* b,unsigned first,unsigned n) {
  unsigned value=0;
  while (n--) value=(value<<1)|b[first++];
  return value;
}
uint32_t fingerprint(const uint32_t* raw,size_t count) {
  uint32_t h=2166136261u;
  for(size_t i=0;i<count;++i)h=(h^static_cast<const volatile uint32_t*>(raw)[i])*16777619u;
  return h;
}
struct Bits {
  const uint8_t* p; size_t length,position=0; bool good=true;
  Bits(const uint8_t* data,size_t n):p(data),length(n*8){}
  unsigned get(unsigned n) {
    if(n>32 || position+n>length){good=false;return 0;}
    unsigned v=0;
    while(n--){v=(v<<1)|((p[position/8]>>(7-position%8))&1);++position;}
    return v;
  }
  unsigned constrained(unsigned lo,unsigned hi) {
    unsigned r=hi-lo,n=0;
    while(r){++n;r>>=1;}
    unsigned v=get(n);
    if(v>hi-lo)good=false;
    return v+lo;
  }
};
bool dataRe(unsigned ports,unsigned sym,unsigned sc,unsigned pci,unsigned sf,unsigned cfi,unsigned rb,bool tdd) {
  if(sym<cfi || sc>=12*rb)return false;
  unsigned l=sym%7;
  // TS 36.211 6.4 and 6.10.1.2: only real port-0 CRS occupy PDSCH in SISO.
  if(ports==1) {
    if((l==0||l==4)&&sc%6==(pci+(l==4?3:0))%6)return false;
  } else if((l==0||(l==1&&ports==4)||l==4)&&sc%3==pci%3)return false;
  if((sf==0||sf==5)&&(tdd?sym==13:(sym==5||sym==6))&&sc>=6*rb-36&&sc<6*rb+36)return false;
  if(sf==0&&sym>=7&&sym<=10&&sc>=6*rb-36&&sc<6*rb+36)return false;
  return true;
}
} // namespace

static unsigned groups(const Mib& m) {
  if (!m.valid || m.extendedPhich || !bandwidth(m.resourceBlocks).rb || (m.ports!=1 && m.ports!=2 && m.ports!=4))return 0;
  // 36.211 normal PHICH, ceil(Ng * NRB / 8).
  const unsigned n=m.resourceBlocks;
  if (m.phichResource==1.f/6) return (n+47)/48;
  if (m.phichResource==.5f) return (n+15)/16;
  if (m.phichResource==1.f) return (n+7)/8;
  if (m.phichResource==2.f) return (n+3)/4;
  return 0;
}
bool RfDecoder::configureCell(const Mib& m) {
  const unsigned n=groups(m);
  if (!n) return false;
  ports_=m.ports; phichGroups_=n;blocks_=m.resourceBlocks;phichNg_=m.phichResource;
  return true;
}
bool RfDecoder::sameCellProfile(const Mib& m) const {
  return ports_==m.ports && blocks_==m.resourceBlocks && phichNg_==m.phichResource && phichGroups_==groups(m);
}
bool RfDecoder::reserve() {
  if(sampleBanks_[0])return true;
  // Several separately checked allocations fit the ESP32's multiple SRAM
  // regions without overflowing its much smaller static DRAM linker segment.
  allocationFailure=1;
#if defined(ARDUINO_ARCH_ESP32)
  sampleBanks_[0]=static_cast<uint32_t*>(heap_caps_malloc(IramWords*4,MALLOC_CAP_EXEC|MALLOC_CAP_32BIT));
  // The capture aperture's IRAM alias begins at 0x400a8000. Do not borrow it.
  if(sampleBanks_[0]&&(reinterpret_cast<uintptr_t>(sampleBanks_[0])<0x40080000u||
      reinterpret_cast<uintptr_t>(sampleBanks_[0])+IramWords*4>0x400a8000u)){
    heap_caps_free(sampleBanks_[0]);sampleBanks_[0]=nullptr;
  }
#else
  sampleBanks_[0]=new(std::nothrow) uint32_t[IramWords];
#endif
  if(!sampleBanks_[0]){release();return false;}
  sampleBanks_[1]=new(std::nothrow) uint32_t[StorageWords-IramWords];
  if(!sampleBanks_[1]){release();return false;}
  allocationFailure=2;turbo_=new(std::nothrow) TransportDecoder;if(!turbo_){release();return false;}
  allocationFailure=3;pilots_=new(std::nothrow) Complex[2][4][72];if(!pilots_){release();return false;}
  allocationFailure=4;fft_=new(std::nothrow) Complex[2048];if(!fft_){release();return false;}
  allocationFailure=5;powers_=new(std::nothrow) float[PowerCapacity];if(!powers_){release();return false;}
  allocationFailure=6;control_=new(std::nothrow) float[16*72];if(!control_){release();return false;}
  allocationFailure=7;ring_=new(std::nothrow) Complex[256];if(!ring_){release();return false;}
  allocationFailure=0;
  return true;
}
void RfDecoder::release() {
#if defined(ARDUINO_ARCH_ESP32)
  heap_caps_free(sampleBanks_[0]);
#else
  delete[] sampleBanks_[0];
#endif
  delete[] sampleBanks_[1];delete[] fft_;delete[] ring_;delete[] pilots_;delete[] powers_;delete[] control_;delete turbo_;
  sampleBanks_[0]=sampleBanks_[1]=nullptr;fft_=ring_=nullptr;pilots_=nullptr;powers_=control_=nullptr;turbo_=nullptr;
  timeCount_=narrowCount_=0;
}

uint32_t RfDecoder::loadWord(size_t index) const {
  // Volatile is intentional: Xtensa must issue L32I, not an FPU load from IRAM.
  const volatile uint32_t* p=index<IramWords?sampleBanks_[0]+index:sampleBanks_[1]+index-IramWords;
  return *p;
}
void RfDecoder::storeWord(size_t index,uint32_t value) {
  volatile uint32_t* p=index<IramWords?sampleBanks_[0]+index:sampleBanks_[1]+index-IramWords;
  *p=value;
}
Complex RfDecoder::loadComplex(size_t index) const {
  union Word { uint32_t u; float f; } a,b;
  a.u=loadWord(index);b.u=loadWord(index+1);return {a.f,b.f};
}
void RfDecoder::storeComplex(size_t index,Complex value) {
  union Word { uint32_t u; float f; } a,b;
  a.f=value.r;b.f=value.i;storeWord(index,a.u);storeWord(index+1,b.u);
}
Complex RfDecoder::timeSample(size_t index) const {
  uint32_t word=loadWord(index);
  return {int16_t(word&65535)/16.f,int16_t(word>>16)/16.f};
}

int siWindowOffset(unsigned windowMs,unsigned attempt) {
  if(!windowMs||windowMs>40)return -1;
  const unsigned step=attempt%(2*windowMs-1);
  unsigned index=step%2?(step+1)/2:0;
  for(unsigned subframe=0;subframe<10;++subframe)
    for(unsigned offset=subframe;offset<windowMs;offset+=10)
      if(index--==0)return int(offset);
  return -1;
}

bool fitFramePeriod(double first,unsigned firstSfn,double last,unsigned lastSfn,double& period) {
  if(!std::isfinite(first)||!std::isfinite(last)||first<0||last<=first||last-first>60000000||
      firstSfn>=1024||lastSfn>=1024)return false;
  int64_t n=int64_t(std::llround((last-first)/10000.2459));
  if(n<=0||(firstSfn+n)%1024!=lastSfn)return false;
  double fitted=(last-first)/double(n);
  if(fitted<=9999||fitted>=10001)return false;
  period=fitted;return true;
}

Result sib8ReferenceUptime(const SiSchedule& schedule,unsigned capturedSfn,unsigned subframe,
                            uint64_t stamp,int timing,double period,int64_t& reference) {
  if((!schedule.hasSib8&&!schedule.hasSib16)||!schedule.periodFrames||schedule.periodFrames>512||capturedSfn>=1024||
     subframe>9||!schedule.windowMs||schedule.startMs+schedule.windowMs>schedule.periodFrames*10||
     !std::isfinite(period)||period<=9999||period>=10001||timing < -80||timing>320||
     stamp>uint64_t(INT64_MAX)-1000000)return Result::InvalidReference;
  unsigned position=(capturedSfn%schedule.periodFrames)*10+subframe;
  if(position<schedule.startMs||position>=schedule.startMs+schedule.windowMs)return Result::InvalidReference;
  unsigned boundary=(schedule.startMs+schedule.windowMs+9)/10;
  int framesAhead=int(boundary)-int(capturedSfn%schedule.periodFrames);
  if(framesAhead<0||framesAhead>5)return Result::InvalidReference;
  double frameStart=double(stamp)+timing*period/153600.0-subframe*period/10;
  double result=frameStart+framesAhead*period;
  if(result<0)return Result::InvalidReference;
  reference=int64_t(std::llround(result));return Result::Ok;
}

Result parseSib1Schedule(const uint8_t* payload,size_t bytes,SiSchedule& schedule) {
  schedule={};
  if(!payload||!bytes||bytes>MaxTransportBits/8)return Result::InvalidInput;
  Bits b(payload,bytes);
  if(b.get(1)!=0||b.get(1)!=1)return Result::Unsupported;
  bool pmax=b.get(1),tdd=b.get(1);
  schedule.extensions=b.get(1);
  schedule.hasCsg=b.get(1);
  schedule.plmns=uint8_t(b.constrained(1,6));
  for(unsigned i=0;i<schedule.plmns&&b.good;++i){
    NetworkId& net=schedule.networks[i];
    if(b.get(1)){
      for(unsigned j=0;j<3;++j)net.mcc=10*net.mcc+b.constrained(0,9);
    }else if(i)net.mcc=schedule.networks[i-1].mcc;
    else return Result::MalformedRrc;
    net.digits=uint8_t(b.constrained(2,3));
    for(unsigned j=0;j<net.digits;++j)net.mnc=10*net.mnc+b.constrained(0,9);
    net.reserved=!b.get(1);
  }
  schedule.tac=uint16_t(b.get(16));schedule.cellId=b.get(28);
  schedule.barred=!b.get(1);schedule.reselect=!b.get(1);
  schedule.csgMemberOnly=b.get(1);
  if(schedule.hasCsg)schedule.csgId=b.get(27);
  bool rxOffset=b.get(1);
  schedule.minRxDbm=int16_t(2*(int(b.constrained(0,48))-70));
  if(rxOffset)schedule.rxOffsetDb=int8_t(2*b.constrained(1,8));
  schedule.hasPmax=pmax;
  if(pmax)schedule.pmax=int8_t(int(b.constrained(0,63))-30);
  schedule.band=uint8_t(b.constrained(1,64));
  unsigned entries=schedule.entries=uint8_t(b.constrained(1,32));
  unsigned used=0;
  unsigned selected=0, selected16=0;
  for(unsigned i=0;i<entries&&b.good;++i){
    unsigned periodicity=b.constrained(0,6),types=b.constrained(0,31);
    if(!b.good||used+types>sizeof(schedule.types))return Result::MalformedRrc;
    schedule.periods[i]=uint16_t(8u<<periodicity);
    bool hasTime=false, has16=false;
    for(unsigned j=0;j<types&&b.good;++j){
      unsigned t;
      if(b.get(1)){
        if(b.get(1))return Result::Unsupported;
        t=16+b.get(6);
      }else t=b.get(4);
      schedule.types[used++]=uint8_t(t);
      if(t==5)hasTime=true;
      if(t==13)has16=true;
    }
    schedule.bounds[i+1]=uint8_t(used);
    if(has16) {
      if(schedule.hasSib16)return Result::MalformedRrc;
      schedule.hasSib16=true; schedule.period16=uint16_t(8u<<periodicity);selected16=i;
    }
    if(hasTime){
      if(schedule.hasSib8)return Result::MalformedRrc;
      schedule.hasSib8=true;schedule.periodFrames=uint16_t(8u<<periodicity);selected=i;
    }
  }
  if(tdd){
    schedule.tddConfig=uint8_t(b.constrained(0,6));
    schedule.specialPattern=uint8_t(b.constrained(0,8));
  }
  const uint8_t windows[7]={1,2,5,10,15,20,40};
  unsigned w=b.constrained(0,6);
  if(!b.good||w>=7)return Result::MalformedRrc;
  schedule.windowMs=windows[w];schedule.startMs=uint16_t(selected*schedule.windowMs);
  schedule.tag=uint8_t(b.get(5));
  if(!b.good)return Result::MalformedRrc;
  if(tdd&&schedule.band!=38)return Result::Unsupported;
  if(!tdd&&schedule.band==38)return Result::MalformedRrc;
  // Later noncritical extensions cannot alter these Release-8 root fields.
  if(!schedule.hasSib8&&!schedule.hasSib16)return Result::NoTime;
  if(schedule.hasSib16) {
    schedule.start16=uint16_t(selected16*schedule.windowMs);
    if(schedule.start16+schedule.windowMs>schedule.period16*10)return Result::MalformedRrc;
    if(!schedule.hasSib8) {schedule.startMs=schedule.start16;schedule.periodFrames=schedule.period16;}
  }
  if(schedule.startMs+schedule.windowMs>schedule.periodFrames*10)return Result::MalformedRrc;
  return Result::Ok;
}

bool RfDecoder::resample(const uint32_t* raw,size_t count,double offset,bool narrow) {
  if(!reserve())return false;
  if(!raw||count<12000||count>16380||!std::isfinite(offset)||std::fabs(offset)>7000000)return false;
  bool varying=false;
  for(size_t j=5;j<count;++j)if((raw[j]&0xfffff)!=(raw[4]&0xfffff)){varying=true;break;}
  if(!varying)return false;
  size_t first=narrow?4:0;
  size_t n=narrow&&!tdd_?std::min(size_t(13400),count-first):count-first;
  unsigned up=narrow?3:24;
  Complex mean{0,0};
  for(size_t i=0;i<n;++i)mean=mean+signedIq(raw[first+i]);
  mean=mean/float(n);
  size_t outputs=(n*up+24)/25;
  if(narrow&&outputs>2048)return false;
  Complex step=phase(-2*Pi*offset/16000000),rotation{1,0};
  size_t filled=0;
  for(size_t m=0;m<outputs;++m){
    if(m%512==0&&stopping())return false;
    if(service&&m%512==0)service();
    int center=int(m*25+250),last=center/int(up);
    while(filled<n&&filled<=size_t(last)){
      if(filled%256==0)rotation=phase(-2*Pi*offset*double(filled)/16000000);
      ring_[filled%256]=(signedIq(raw[first+filled])-mean)*rotation;
      rotation=rotation*step;++filled;
    }
    int begin=std::max(0,(center-500+int(up)-1)/int(up));
    Complex sum{0,0};
    for(int j=begin;j<=last&&j<int(n);++j){
      int tap=center-j*int(up);
      if(tap>=0&&tap<=500)sum=sum+ring_[unsigned(j)%256]*(Fir[tap]*up);
    }
    if(narrow)storeComplex(m*2,sum);
    else{
      if(std::fabs(sum.r)>2047||std::fabs(sum.i)>2047)return false;
      uint16_t r=uint16_t(int16_t(std::lround(sum.r*16))),q=uint16_t(int16_t(std::lround(sum.i*16)));
      storeWord(m,uint32_t(r)|(uint32_t(q)<<16));
    }
  }
  if(narrow)narrowCount_=outputs;else timeCount_=outputs;
  return true;
}

// TDD separates SSS and PSS by 412 samples. Their phase difference is
// periodic in 4.660 kHz, smaller than the blind CFO search step. Resolve
// the branch against PSS energy at the same lag before using PBCH.
template<class Sample>
static float unwrapTdd(const Complex* base,Sample sample,float coarse,float residual) {
  float best=-1,answer=coarse+residual;
  for(int branch=-2;branch<=2;++branch){
    float f=coarse+residual+branch*(1920000.f/412);
    Complex z={0,0},rot={1,0},inc=phase(-2*Pi*f/1920000);
    for(unsigned i=0;i<128;++i){z=z+sample(i)*base[i].conjugate()*rot;rot=rot*inc;}
    if(z.power()>best){best=z.power();answer=f;}
  }
  return answer;
}

Sync RfDecoder::acquire(const uint32_t* raw,size_t count,double offset,unsigned pci,
                         float coarse,bool sweep) {
  // Useful symbol starts, normal CP, in 1.92 MS/s samples from sf 0/5.
  const unsigned gap=tdd_?412:137, pssPosition=tdd_?2204:832;
  Sync result;
  pssPeak=sssPeak=0;
  rawStable=true;
  if(!raw||count<12000||count>16380)return result;
  uint32_t before=fingerprint(raw,count);
  if(pci>503||!resample(raw,count,offset,true))return result;
  Complex sequence[62],base[128],templ[128];
  float sss0[62],sss5[62];
  pss(pci%3,sequence);sss(pci,0,sss0);sss(pci,5,sss5);
  std::fill(base,base+128,Complex{0,0});
  for(unsigned j=0;j<62;++j)base[syncBin(j)]=sequence[j];
  fft(base,128,true);
  const int tries=sweep?13:1;
  for(int hypothesis=0;hypothesis<tries;++hypothesis){
    if(stopping())return {};
    float cfo=sweep?float(-75000+12500*hypothesis):coarse;
    for(unsigned j=0;j<128;++j)templ[j]=base[j]*phase(2*Pi*cfo*j/1920000);
    float templateEnergy=0;
    for(auto v:templ)templateEnergy+=v.power();
    float energy=0;
    for(unsigned j=0;j<128;++j)energy+=narrow(j).power();
    for(size_t start=0;start+128<=narrowCount_;++start){
      if(start){energy+=narrow(start+127).power()-narrow(start-1).power();}
      if(start<gap+24||start+152>=narrowCount_)continue;
      Complex correlation{0,0};
      for(unsigned j=0;j<128;++j)correlation=correlation+narrow(start+j)*templ[j].conjugate();
      float score=correlation.power()/std::max(templateEnergy*energy,1e-20f);
      pssPeak=std::max(pssPeak,score);
      if(score<.15f)continue;
      Complex hp[62],equalized[62];
      for(unsigned j=0;j<128;++j)fft_[j]=narrow(start+j)*phase(-2*Pi*cfo*(start+j)/1920000);
      fft(fft_,128);
      for(unsigned j=0;j<62;++j)hp[j]=fft_[syncBin(j)]*sequence[j].conjugate();
      for(unsigned j=0;j<128;++j)fft_[j]=narrow(start-gap+j)*phase(-2*Pi*cfo*(start-gap+j)/1920000);
      fft(fft_,128);
      float norm=0;Complex correlations[2]={{0,0},{0,0}};
      for(unsigned j=0;j<62;++j){
        equalized[j]=fft_[syncBin(j)]*hp[j].conjugate();norm+=equalized[j].power();
        correlations[0]=correlations[0]+equalized[j]*sss0[j];
        correlations[1]=correlations[1]+equalized[j]*sss5[j];
      }
      unsigned half=correlations[1].power()>correlations[0].power()?1:0;
      float secondary=correlations[half].power()/std::max(62*norm,1e-20f);
      sssPeak=std::max(sssPeak,secondary);
      if(secondary<.20f||score*secondary<=result.pssScore*result.sssScore)continue;
      Complex cross{0,0};
      const float* ss=half?sss5:sss0;
      for(unsigned j=0;j<62;++j)cross=cross+hp[j].conjugate()*fft_[syncBin(j)]*ss[j];
      float residual=float(-std::atan2(cross.i,cross.r)/(2*Pi*gap/1920000));
      result.found=true;result.pci=uint16_t(pci);result.pssStart=uint16_t(start);
      result.subframe=half?5:0;result.pssScore=score;result.sssScore=secondary;
      result.carrierCorrectionHz=tdd_?unwrapTdd(base,[&](unsigned j){return narrow(start+j);},cfo,residual):cfo+residual;
      result.frameOffsetUs=.25+(double(start)-pssPosition)/1.92-result.subframe*1000.02459;
    }
    if(service)service();
  }
  rawStable=fingerprint(raw,count)==before;
  if(!rawStable)result.found=false;
  return result;
}

Sync RfDecoder::discover(const uint32_t* raw,size_t count,double offset,
                         const uint16_t* excluded,size_t excludedCount,uint16_t wantedPci) {
  // Useful symbol starts, normal CP, in 1.92 MS/s samples from sf 0/5.
  const unsigned gap=tdd_?412:137, pssPosition=tdd_?2204:832;
  Sync result;
  pssPeak=sssPeak=0;rawStable=true;
  if((wantedPci!=65535&&wantedPci>503)||!raw||count<12000||count>16380||excludedCount>504||(!excluded&&excludedCount))return result;
  const uint32_t before=fingerprint(raw,count);
  if(!resample(raw,count,offset,true))return result;
  // Preserve narrow samples for MIB decoding. Cache the wide correlation FFT
  // in unused sample-arena words, with integer-only access to its IRAM bank.
  constexpr unsigned N=2048, Cache=4096;
  for(unsigned j=0;j<N;++j)fft_[j]=j<narrowCount_?narrow(j):Complex{0,0};
  fft(fft_,N);
  for(unsigned j=0;j<N;++j)storeComplex(Cache+2*j,fft_[j]);
  float energy=0;
  for(unsigned j=0;j<128;++j)energy+=narrow(j).power();
  for(size_t start=0;start+128<=narrowCount_;++start){
    if(start)energy+=narrow(start+127).power()-narrow(start-1).power();
    powers_[start]=std::max(energy,1e-20f);
  }
  Complex sequence[62],base[128],templ[128],hp[62],secondaryData[62];
  float sssSequence[62];
  for(unsigned root=0;root<3;++root){
    if(wantedPci!=65535&&root!=wantedPci%3u)continue;
    pss(root,sequence);std::fill(base,base+128,Complex{0,0});
    for(unsigned j=0;j<62;++j)base[syncBin(j)]=sequence[j];
    fft(base,128,true);
    for(int hypothesis=0;hypothesis<13;++hypothesis){
      if(stopping())return {};
      const float cfo=float(-75000+12500*hypothesis);
      float templateEnergy=0;
      std::fill(fft_,fft_+N,Complex{0,0});
      for(unsigned j=0;j<128;++j){
        templ[j]=base[j]*phase(2*Pi*cfo*j/1920000);
        templateEnergy+=templ[j].power();fft_[j]=templ[j];
      }
      fft(fft_,N);
      for(unsigned j=0;j<N;++j)fft_[j]=loadComplex(Cache+2*j)*fft_[j].conjugate();
      fft(fft_,N,true);
      // Correlation output is overwritten by the candidate's 128-point FFTs.
      // Keep only bounded strongest peaks, then verify them with the direct
      // matched filter and an independent SSS correlation.
      struct Peak { unsigned start; float score; } peaks[4]={};
      for(unsigned start=gap+24;start+152<narrowCount_;++start){
        const float score=fft_[start].power()/(templateEnergy*powers_[start]);
        pssPeak=std::max(pssPeak,score);
        if(score<.15f)continue;
        for(unsigned k=0;k<4;++k)if(score>peaks[k].score){
          for(unsigned m=3;m>k;--m)peaks[m]=peaks[m-1];
          peaks[k]={start,score};break;
        }
      }
      for(const auto& peak:peaks){
        if(!peak.score)continue;
        const unsigned start=peak.start;
        Complex direct{0,0};
        for(unsigned j=0;j<128;++j)direct=direct+narrow(start+j)*templ[j].conjugate();
        const float score=direct.power()/(templateEnergy*powers_[start]);
        if(score<.15f)continue;
        for(unsigned j=0;j<128;++j)fft_[j]=narrow(start+j)*phase(-2*Pi*cfo*(start+j)/1920000);
        fft(fft_,128);
        for(unsigned j=0;j<62;++j)hp[j]=fft_[syncBin(j)]*sequence[j].conjugate();
        for(unsigned j=0;j<128;++j)fft_[j]=narrow(start-gap+j)*phase(-2*Pi*cfo*(start-gap+j)/1920000);
        fft(fft_,128);
        float norm=0;
        for(unsigned j=0;j<62;++j){
          secondaryData[j]=fft_[syncBin(j)];norm+=(secondaryData[j]*hp[j].conjugate()).power();
        }
        for(unsigned group=0;group<168;++group){
          if(group%32==0&&stopping())return {};
          const unsigned pci=3*group+root;
          if(wantedPci!=65535&&wantedPci!=pci)continue;
          bool skip=false;
          for(size_t k=0;k<excludedCount;++k)if(excluded[k]==pci){skip=true;break;}
          if(skip)continue;
          for(unsigned half=0;half<2;++half){
            sss(pci,half?5:0,sssSequence);
            Complex correlation{0,0};
            for(unsigned j=0;j<62;++j)correlation=correlation+secondaryData[j]*hp[j].conjugate()*sssSequence[j];
            const float secondary=correlation.power()/std::max(62*norm,1e-20f);
            sssPeak=std::max(sssPeak,secondary);
            if(secondary<.20f||score*secondary<=result.pssScore*result.sssScore)continue;
            Complex cross{0,0};
            for(unsigned j=0;j<62;++j)cross=cross+hp[j].conjugate()*secondaryData[j]*sssSequence[j];
            const float residual=float(-std::atan2(cross.i,cross.r)/(2*Pi*gap/1920000));
            result.found=true;result.pci=uint16_t(pci);result.pssStart=uint16_t(start);
            result.subframe=half?5:0;result.pssScore=score;result.sssScore=secondary;
            result.carrierCorrectionHz=tdd_?unwrapTdd(base,[&](unsigned j){return narrow(start+j);},cfo,residual):cfo+residual;
            result.frameOffsetUs=.25+(double(start)-pssPosition)/1.92-result.subframe*1000.02459;
          }
        }
      }
      if(service)service();
    }
  }
  rawStable=fingerprint(raw,count)==before;
  if(!rawStable)result.found=false;
  return result;
}

Mib RfDecoder::readMib(const Sync& sync) {
  Mib mib;
  // PBCH starts at +970 in sf0. With TDD it precedes the PSS. An
  // arbitrary discovery capture can contain both syncs but miss PBCH.
  const int pbch=int(sync.pssStart)+(tdd_?-1234:138);
  if(!sync.found||sync.subframe!=0||sync.pssStart<(tdd_?412:137)||
     pbch<0||size_t(pbch)+539>narrowCount_)return mib;
  const unsigned pci=sync.pci;
  for(unsigned sym=0;sym<4;++sym){
    unsigned first=unsigned(pbch)+137*sym;
    for(unsigned j=0;j<128;++j)fft_[j]=narrow(first+j)*phase(-2*Pi*sync.carrierCorrectionHz*(first+j)/1920000);
    fft(fft_,128);
    for(unsigned j=0;j<72;++j)pilots_[0][sym][j]=fft_[j<36?92+j:j-35];
  }
  for(unsigned port=0;port<4;++port){
    unsigned l=port<2?0:1,v[4]={0,3,3,0};
    unsigned shift=(v[port]+pci)%6;
    Gold gold(1024*(14+l+1)*(2*pci+1)+2*pci+1);
    for(unsigned j=0;j<104;++j){gold.bit();gold.bit();}
    Complex h[12];
    for(unsigned j=0;j<12;++j){Complex r{gold.sign()/Sqrt2,gold.sign()/Sqrt2};h[j]=pilots_[0][l][shift+6*j]*r.conjugate();}
    for(unsigned sc=0;sc<72;++sc){
      float pos=(float(sc)-shift)/6;
      unsigned low=pos<0?0:unsigned(pos);
      pilots_[1][port][sc]=pos<=0?h[0]:(low>=11?h[11]:interpolate(h[low],h[low+1],pos-low));
    }
  }
  uint16_t scs[240];uint8_t syms[240];unsigned used=0;
  for(unsigned sym=0;sym<4;++sym)for(unsigned sc=0;sc<72;++sc){
    if(sym<2&&sc%3==pci%3)continue;
    scs[used]=uint16_t(sc);syms[used++]=uint8_t(sym);
  }
  if(used!=240)return mib;
  const unsigned portOptions[3]={4,2,1};
  for(unsigned ports:portOptions){
    for(unsigned k=0;k<240;k+=2){
      Complex a=pilots_[0][syms[k]][scs[k]],b=pilots_[0][syms[k+1]][scs[k+1]];
      if(ports==1){
        for(unsigned j=0;j<2;++j){Complex h=pilots_[1][0][scs[k+j]];powers_[k+j]=h.power();
          fft_[k+j]=pilots_[0][syms[k+j]][scs[k+j]]*h.conjugate()/(h.power()+1e-12f);}
      }else{
        unsigned p=ports==2?0:(k%4==0?0:1),q=ports==2?1:(k%4==0?2:3);
        Complex h0=(pilots_[1][p][scs[k]]+pilots_[1][p][scs[k+1]])*.5f;
        Complex h1=(pilots_[1][q][scs[k]]+pilots_[1][q][scs[k+1]])*.5f;
        float power=h0.power()+h1.power();powers_[k]=powers_[k+1]=power;
        fft_[k]=(h0.conjugate()*a+h1*b.conjugate())/(power+1e-12f);
        fft_[k+1]=(h0.conjugate()*b-h1*a.conjugate())/(power+1e-12f);
      }
    }
    std::copy(powers_,powers_+240,powers_+240);float scale=median(powers_,240);
    for(unsigned weighting=0;weighting<2;++weighting)for(unsigned ph=0;ph<4;++ph){
      if(stopping())return {};
      Gold scramble(pci);for(unsigned j=0;j<ph*480;++j)scramble.bit();
      for(unsigned k=0;k<240;++k){
        float factor=weighting?1:std::min(powers_[240+k]/scale,10.f);
        control_[2*k]=std::max(-20.f,std::min(20.f,fft_[k].r*factor))*scramble.sign();
        control_[2*k+1]=std::max(-20.f,std::min(20.f,fft_[k].i*factor))*scramble.sign();
      }
      uint8_t bits[24];uint16_t mask=ports==4?0x5555:(ports==2?0xffff:0);
      if(decodeSiControl(control_,480,24,bits,sizeof(bits),service,mask,true)!=Result::Ok)continue;
      unsigned bandwidth=readBits(bits,0,3);
      if(bandwidth>5||readBits(bits,14,10))continue;
      const unsigned rb[6]={6,15,25,50,75,100};const float ng[4]={1.f/6,.5f,1,2};
      mib.raw24=readBits(bits,0,24);mib.valid=true;mib.resourceBlocks=uint16_t(rb[bandwidth]);mib.ports=uint8_t(ports);
      mib.sfn=uint16_t(4*readBits(bits,6,8)+ph);mib.extendedPhich=bits[3];
      mib.phichResource=ng[readBits(bits,4,2)];return mib;
    }
  }
  return mib;
}

// 2026-12-28. Reuse the time-sample arena. Quantize each symbol separately
// with room for a QPSK pilot rotation. Wide carriers never grow the arena.
Complex RfDecoder::gridValue(unsigned sym,unsigned sc) const {
  uint32_t v=loadWord(sym*(blocks_*12)+sc);
  return {int16_t(v&65535)*quantum_[sym],int16_t(v>>16)*quantum_[sym]};
}
void RfDecoder::pack(unsigned sym,unsigned sc,Complex z){
  const float gain=1.f/quantum_[sym];
  const uint16_t a=uint16_t(int16_t(std::lround(z.r*gain)));
  const uint16_t b=uint16_t(int16_t(std::lround(z.i*gain)));
  storeWord(sym*(blocks_*12)+sc,uint32_t(a)|(uint32_t(b)<<16));
}
bool RfDecoder::inBand(int bin) const {
  // Check BOTH the original ADC bandwidth and the digital filter after mixing.
  return std::abs(bin-shiftBins_)<490&&std::fabs(bin*15000.0+carrierOffset_)<=7300000;
}
bool RfDecoder::grid(int start,float cfo) {
  const int first=start+80;
  if(first<0||start+15360>int(timeCount_))return false;
  const unsigned width=12*blocks_;
  if(width*14>StorageWords)return false;
  // After shifting, traverse backwards on expansion and forwards on
  // contraction. FFT input is completely loaded before writing each row.
  for(size_t j=0;j<timeCount_-first;++j)storeWord(j,loadWord(first+j));
  visibleBins=0;
  for(unsigned row=0;row<14;++row){
    unsigned sym=width>1096?13-row:row;
    unsigned pos=sym*1096+(sym>=7?8:0);
    Complex rotation=phase(-2*Pi*cfo*(pos+first)/15360000),step=phase(-2*Pi*cfo/15360000);
    for(unsigned j=0;j<1024;++j){
      fft_[j]=timeSample(pos+j)*rotation;rotation=rotation*step;
    }
    fft(fft_,1024);
    float peak=1.f;
    for(unsigned i=0;i<1024;++i)
      peak=std::max(peak,std::max(std::fabs(fft_[i].r),std::fabs(fft_[i].i)));
    quantum_[sym]=peak/22000.f;
    // Changing the mixer by an integer multiple of 15 kHz changes the
    // phase origin at the beginning of each FFT, including the long CP.
    const Complex restore=shiftBins_?phase(2*Pi*shiftBins_*int((pos+first)%1024)/1024):Complex{1,0};
    for(unsigned j=0;j<width;++j){
      const int bin=lteBin(j);
      // A 16 MS/s receiver cannot capture an 18 MHz occupied bandwidth.
      // Erase out-of-band REs, keeping the complete physical RB numbering.
      const bool valid=inBand(bin);
      if(row==0&&valid)++visibleBins;
      Complex value{0,0};
      if(valid){
        value=fft_[(bin-shiftBins_+1024)%1024];
        if(shiftBins_)value=value*restore;
      }
      pack(sym,j,value);
    }
    if(service)service();
  }
  return true;
}
namespace {
unsigned pilotSym(unsigned port,unsigned obs){
  return port<2?(obs/2*7+(obs%2)*4):1+7*obs;
}
unsigned pilotShift(unsigned pci,unsigned port,unsigned sym){
  return (pci+(port<2?3*(unsigned(sym%7==4)+port):3*(sym/7+port-2)))%6;
}
}
Complex RfDecoder::pilot(unsigned port,unsigned obs,unsigned j) const {
  unsigned sym=pilotSym(port,obs);
  return gridValue(sym,pilotShift(pci_,port,sym)+6*j);
}
void RfDecoder::estimate() {
  // Overwrite CRS only. No PBCH/PDCCH/PDSCH data occupy these REs.
  for(unsigned port=0;port<ports_;++port){
    for(unsigned obs=0;obs<(port<2?4u:2u);++obs){
      unsigned sym=pilotSym(port,obs),l=sym%7,ns=2*subframe_+sym/7;
      unsigned first=pilotShift(pci_,port,sym);
      Gold gold(1024*(7*(ns+1)+l+1)*(2*pci_+1)+2*pci_+1);
      for(unsigned j=0;j<110-blocks_;++j){gold.bit();gold.bit();}
      for(unsigned j=0;j<2*blocks_;++j){
        Complex r{gold.sign()/Sqrt2,gold.sign()/Sqrt2};
        unsigned k=first+6*j;
        pack(sym,k,gridValue(sym,k)*r.conjugate());
      }
    }
  }
}

Complex RfDecoder::channel(unsigned port,unsigned sym,unsigned sc) const {
  unsigned n=port<2?4:2,low=0;
  auto t=[&](unsigned obs){return pilotSym(port,obs);};
  while(low+1<n&&t(low+1)<=sym)++low;
  unsigned high=low+1<n?low+1:low;
  if(sym<t(0))low=high=0;
  auto frequency=[&](unsigned obs){
    unsigned first=pilotShift(pci_,port,t(obs));
    float pos=(float(sc)-first)/6;
    unsigned i=pos<0?0:unsigned(pos),last=2*blocks_-1;
    return pos<=0?pilot(port,obs,0):(i>=last?pilot(port,obs,last):
      interpolate(pilot(port,obs,i),pilot(port,obs,i+1),pos-i));
  };
  return low==high?frequency(low):interpolate(frequency(low),frequency(high),float(sym-t(low))/float(t(high)-t(low)));
}

void RfDecoder::equalize(const Complex* data,const uint16_t* sc,const uint8_t* sym,
                         unsigned count,unsigned offset,Complex* out,float* power) const {
  if(ports_==1){
    for(unsigned k=0;k<count;++k){
      const Complex h=channel(0,sym[k],sc[k]);
      power[k]=h.power();
      out[k]=(data[k]*h.conjugate())/(power[k]+1e-12f);
    }
    return;
  }
  for(unsigned k=0;k<count;k+=2){
    unsigned a=ports_==2?0:((offset+k)%4==0?0:1),b=ports_==2?1:((offset+k)%4==0?2:3);
    Complex h00=channel(a,sym[k],sc[k]),h01=channel(a,sym[k+1],sc[k+1]);
    Complex h10=channel(b,sym[k],sc[k]),h11=channel(b,sym[k+1],sc[k+1]);
    power[k]=h00.power()+h11.power();power[k+1]=h01.power()+h10.power();
    out[k]=(h00.conjugate()*data[k]+h11*data[k+1].conjugate())*(Sqrt2/(power[k]+1e-12f));
    out[k+1]=(h01.conjugate()*data[k+1]-h10*data[k].conjugate())*(Sqrt2/(power[k+1]+1e-12f));
  }
}

unsigned RfDecoder::controlRegion(unsigned cfi,unsigned mi) {
  // Encode (k,l) as a 16-bit sort key to limit the ESP32 task stack.
  uint16_t regs[800],available[200];bool excluded[200]={};
  const unsigned half=blocks_*2;
  unsigned count=0,n0=0;
  for(unsigned i=0;i<4;++i)excluded[(i*blocks_/2+pci_)%half]=true;
  for(unsigned i=0;i<half;++i)if(!excluded[i])available[n0++]=uint16_t(i);
  for(unsigned j=0;j<mi*phichGroups_;++j)for(unsigned i=0;i<3;++i)
    excluded[available[(pci_+j+i*n0/3)%n0]]=true;
  for(unsigned sym=0;sym<cfi;++sym){
    unsigned size=(sym==0||(ports_==4&&sym==1))?6:4;
    for(unsigned start=0;start<blocks_*12;start+=size){
      if(sym==0&&excluded[start/6])continue;
      if(count>=800)return 0;
      regs[count++]=uint16_t(4*start+sym);
    }
  }
  std::sort(regs,regs+count);
  const unsigned perm[32]={1,17,9,25,5,21,13,29,3,19,11,27,7,23,15,31,0,16,8,24,4,20,12,28,2,18,10,26,6,22,14,30};
  unsigned rows=(count+31)/32,pad=rows*32-count,used=0;uint16_t rank[16*9];
  for(unsigned col=0;col<32;++col)for(unsigned row=0;row<rows;++row){
    unsigned source=row*32+perm[col];if(source>=pad){if(source-pad<16*9)rank[source-pad]=uint16_t(used);++used;}
  }
  unsigned cces=std::min(count/9,16u),bits=cces*72;
  Gold gold(subframe_*512+pci_);
  for(unsigned j=0;j<cces*9;++j){
    unsigned index=(rank[j]+count-pci_%count)%count;const unsigned start=regs[index]/4,l=regs[index]%4;
    const unsigned size=(l==0||(ports_==4&&l==1))?6:4;
    Complex data[4],out[4];float power[4],sorted[4];uint16_t sc[4];uint8_t sym[4];unsigned n=0;
    for(unsigned k=start;k<start+size;++k){
      // In the control region a single CRS port reserves both 0 and 1.
      if(size==6&&k%3==pci_%3)continue;
      sc[n]=uint16_t(k);sym[n]=uint8_t(l);data[n]=gridValue(l,k);++n;
    }
    if(n!=4)return 0;
    equalize(data,sc,sym,4,0,out,power);std::copy(power,power+4,sorted);float scale=median(sorted,4);
    for(unsigned k=0;k<4;++k){
      float factor=std::min(power[k]/scale,10.f);
      control_[8*j+2*k]=out[k].r*factor*gold.sign();
      control_[8*j+2*k+1]=out[k].i*factor*gold.sign();
    }
  }
  return bits;
}

Result RfDecoder::sharedChannel(const SiGrant& allocation,unsigned cfi,unsigned rv,unsigned tbs,uint8_t* payload) {
  unsigned total=0,used=0;Complex data[4],out[4];uint16_t sc[4];uint8_t syms[4];float power[4];
  // With one port, three CRS-bearing symbols inside PDSCH each use two
  // RE per RB. The end of an odd-RB allocation need not be a full quartet.
  const unsigned batch=ports_;
  auto assigned=[&](unsigned sym,unsigned k){
    return allocation.selected[sym/7][k/12]&&dataRe(ports_,sym,k,pci_,subframe_,cfi,blocks_,tdd_);
  };
  unsigned expected=0;
  for(unsigned sym=cfi;sym<14;++sym)for(unsigned k=0;k<blocks_*12;++k)
    if(assigned(sym,k))++expected;
  unsigned stride=std::max(1u,(expected+PowerCapacity-1)/PowerCapacity),powerCount=0;
  // A uniform sample of channel powers keeps the reliability median bounded
  // without reserving a full payload-sized float array. No demodulated bits
  // or per-resource-element channel grids are stored.
  for(unsigned sym=cfi;sym<14;++sym)for(unsigned k=0;k<blocks_*12;++k){
    if(!assigned(sym,k))continue;
    sc[used]=uint16_t(k);syms[used]=uint8_t(sym);data[used++]=gridValue(sym,k);
    if(used==batch){
      equalize(data,sc,syms,batch,total,out,power);
      if((total/batch)%stride==0&&powerCount+batch<=PowerCapacity){std::copy(power,power+batch,powers_+powerCount);powerCount+=batch;}
      total+=batch;used=0;
    }
  }
  if(used||!total)return Result::Unsupported;
  float scale=median(powers_,powerCount);
  Result status=turbo_->begin(tbs,rv);if(status!=Result::Ok)return status;
  Gold gold(65535u*16384+subframe_*512+pci_);total=0;used=0;
  for(unsigned sym=cfi;sym<14;++sym){
    if(service)service();
    for(unsigned k=0;k<blocks_*12;++k){
      if(!assigned(sym,k))continue;
      sc[used]=uint16_t(k);syms[used]=uint8_t(sym);data[used++]=gridValue(sym,k);
      if(used==batch){
        equalize(data,sc,syms,batch,total,out,power);
        for(unsigned j=0;j<batch;++j){
          float factor=4*std::min(power[j]/scale,10.f);
          status=turbo_->push(std::max(-30.f,std::min(30.f,out[j].r*factor))*gold.sign());
          if(status!=Result::Ok)return status;
          status=turbo_->push(std::max(-30.f,std::min(30.f,out[j].i*factor))*gold.sign());
          if(status!=Result::Ok)return status;
        }
        total+=batch;used=0;
      }
    }
  }
  return turbo_->finish(payload,MaxTransportBits/8,8,service);
}

Result RfDecoder::readSystem(const uint32_t* raw,size_t count,double offset,unsigned pci,unsigned subframe,
                              uint8_t* payload,size_t& bytes) {
  bytes=0;grants=0;grantsSeen=0;assignedBits=transportBits=0;cpScore=0;
  localized=distributed=compact=ctrlSymbols=aggregationLevel=visibleBins=0;
  firstRb=rbCount=gap=mcs=redundancy=0;format1c=false;appliedCfoHz=0;timingStart=0;
  assignedBins=coveredBins=0;edgeHint=0;shiftBins_=0;
  if(!payload||pci>503||subframe>9||!std::isfinite(offset)||std::fabs(offset)>7000000)return Result::InvalidInput;
  if(tdd_ && (assignment_==UnknownTdd ? subframe!=5 : !fullDownlink(assignment_,subframe)))
    return Result::Unsupported;
  pci_=pci;subframe_=subframe;carrierOffset_=offset;
  lastMi=tdd_?phichMi(assignment_,subframe):1;
  // 100 RB only. Keep the newly acquired edge inside the 15.36 MS/s
  // resampler. A pure RF retune with a centred digital mixer loses it again.
  if(blocks_==100&&std::fabs(offset)>1200000)
    shiftBins_=-int(std::lround(offset/15000.0));
  const double analysisOffset=offset+15000.0*shiftBins_;
  if(!resample(raw,count,analysisOffset,false))return Result::InvalidInput;
  struct Timing{int start;float score,cfo;};Timing candidates[121];unsigned nc=0;
  for(int start=-160;start<=320;start+=4){
    int pos=start;Complex cross{0,0};float ea=0,eb=0;
    for(unsigned sym=0;sym<14;++sym){
      int cp=sym%7==0?80:72;
      int first=std::max(pos+16,32),last=std::min(pos+cp-8,int(timeCount_)-1024-32);
      for(int j=first;j<last;++j){
        Complex a=timeSample(j),b=timeSample(j+1024);
        cross=cross+a.conjugate()*b;ea+=a.power();eb+=b.power();
      }
      pos+=cp+1024;
    }
    candidates[nc++]={start,cross.power()/std::max(ea*eb,1e-20f),float(std::atan2(cross.i,cross.r)*15360000/(2*Pi*1024))};
  }
  std::sort(candidates,candidates+nc,[](const Timing&a,const Timing&b){return a.score>b.score;});
  Timing selected[3];unsigned ns=0;
  for(unsigned i=0;i<nc&&ns<3;++i){
    bool distinct=true;for(unsigned j=0;j<ns;++j)if(std::abs(selected[j].start-candidates[i].start)<24)distinct=false;
    if(distinct)selected[ns++]=candidates[i];
  }
  for(unsigned t=0;t<ns;++t)for(unsigned mode=0;mode<2;++mode){
    if(stopping())return Result::CrcFailed;
    float cfo=mode?0:selected[t].cfo;
    bool retryUnrefined=false;
    for(unsigned refinement=0;refinement<2;++refinement){
      if(refinement&&!retryUnrefined)break;
      float actual=cfo;
      if(!resample(raw,count,analysisOffset,false)||!grid(selected[t].start,cfo))continue;
      estimate();
      if(refinement==0){
        Complex cross{0,0};float ea=0,eb=0;
        for(unsigned port=0;port<std::min(ports_,2u);++port)for(unsigned obs=0;obs<2;++obs)for(unsigned j=0;j<2*blocks_;++j){
          Complex a=pilot(port,obs,j),b=pilot(port,obs+2,j);cross=cross+a.conjugate()*b;ea+=a.power();eb+=b.power();
        }
        float coherence=std::sqrt(cross.power()/std::max(ea*eb,1e-20f));
        if(coherence>.1f){
          float fine=float(std::atan2(cross.i,cross.r)/(2*Pi*.0005));
          retryUnrefined=std::fabs(fine)>3;
          actual+=fine;
          if(!resample(raw,count,analysisOffset,false)||!grid(selected[t].start,actual))continue;
          estimate();
        }
      }
      timingStart=selected[t].start;cpScore=selected[t].score;appliedCfoHz=actual;
      const auto profile=bandwidth(blocks_);
      // Before SIB1, subframe 5 can have mi 0, 1 or 2. Try all three
      // PHICH maps on the same captured grid, with independent CRC checks.
      const unsigned trials=tdd_&&assignment_==UnknownTdd?3:1;
      for(unsigned trial=0;trial<trials;++trial)for(unsigned code=1;code<=3;++code){
        const unsigned mi=trials==3?trial:(tdd_?phichMi(assignment_,subframe):1);
        const unsigned cfi=code+(blocks_<=10);
        if(stopping())return Result::CrcFailed;
        unsigned length=controlRegion(cfi,mi),cces=length/72;
        for(unsigned aggregation=4;aggregation<=8;aggregation+=4)
          for(unsigned firstCce=0;firstCce+aggregation<=cces;firstCce+=aggregation){
            if(stopping())return Result::CrcFailed;
            uint8_t bits[32];
            for(unsigned fmt=0;fmt<2;++fmt){
              const unsigned len=fmt?profile.bits1c:dci1aLength(profile,tdd_);
              if(decodeSiControl(control_+firstCce*72,aggregation*72,len,bits,sizeof(bits),service,0xffff,true)!=Result::Ok)continue;
              SiGrant g;
              if(!siGrant(bits,len,blocks_,g,tdd_))continue;
              lastMi=mi;
              ++grantsSeen;
              if(g.compact)++compact;
              else if(g.gap)++distributed;
              else ++localized;
              firstRb=g.first;rbCount=g.count;gap=g.gap;format1c=g.compact;
              assignedBits=g.bits;mcs=g.index;aggregationLevel=aggregation;ctrlSymbols=cfi;
              assignedBins=coveredBins=0;edgeHint=0;
              if(!g.bits||g.bits>MaxTransportBits)continue;
              ++grants;
              if(!g.gap){
                assignedBins=g.count*12;
                for(unsigned j=g.first*12;j<(g.first+g.count)*12;++j)
                  if(inBand(lteBin(j)))++coveredBins;
                if(blocks_==100&&coveredBins<assignedBins){
                  edgeHint=(2*g.first+g.count<blocks_)?-1:1;
                  // No demodulator can recover a wholly erased allocation.
                  // End this capture immediately so tracking is still fresh.
                  if(!coveredBins){redundancy=g.rv;return Result::OutsidePassband;}
                }
              }
              // SI-RNTI with format 1C has no explicit RV. Check the
              // four possibilities and keep only a valid transport CRC.
              const unsigned seq[]={0,2,3,1};
              for(unsigned i=0;i<(g.compact?4u:1u);++i){
                if(stopping())return Result::CrcFailed;
                redundancy=g.compact?seq[i]:g.rv;
                Result status=sharedChannel(g,cfi,redundancy,g.bits,payload);
                if(status==Result::Ok){bytes=g.bits/8;transportBits=g.bits;return status;}
              }
            }
          }
      }
    }
  }
  return grantsSeen&&!grants?Result::Unsupported:Result::CrcFailed;
}
} // namespace esp32_lte_time
