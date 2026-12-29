// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include <stdint.h>
#include <string.h>

namespace esp32_lte_time {
// B38 TDD plus reachable FDD downlink ranges for bands 1/2/3/4/7/9/10/23/25/30
// and their overlapping extensions. Units: 100 kHz. This is a search plan,
// not a claim of RF sensitivity or time-message support across these bands.
struct ScanRange { uint16_t first, last; };
class CellScanPlan {
 public:
  static constexpr unsigned rangeCount() { return 6; }
  static ScanRange range(unsigned i) {
    const ScanRange ranges[]={{21100,21999},{19300,19949},{18420,18799},
                              {23500,23599},{26200,26899},{25700,26199}};
    return i<rangeCount()?ranges[i]:ScanRange{0,0};
  }
  static unsigned count() {
    unsigned n=0;
    for(unsigned i=0;i<rangeCount();++i){auto r=range(i);n+=r.last-r.first+1;}
    return n;
  }
  // First pass: 5 MHz centers, from the middle of each range outward. Then
  // every remaining 100 kHz raster point. No frequency or PCI learned at the
  // bench is stored. All raster points occur exactly once per complete pass.
  static uint16_t frequency(unsigned index) {
    index%=count();
    for(unsigned i=0;i<rangeCount();++i){
      auto r=range(i);const int first=(r.first+49)/50,last=r.last/50;
      const int center=(first+last+1)/2;
      for(int step=0;step<=2*(last-first+1);++step){
        const int p=center+(step%2?-(step+1)/2:step/2);
        if(p<first||p>last)continue;
        if(index--==0)return uint16_t(p*50);
      }
    }
    for(unsigned i=0;i<rangeCount();++i){
      auto r=range(i);
      for(unsigned f=r.first;f<=r.last;++f){
        if(f%50==0)continue;
        if(index--==0)return uint16_t(f);
      }
    }
    return 0;
  }
  // Modified 2026-12-27. Try common B1/B7 and reachable B3 centres first.
  // Keep the entire original union, including the 100 kHz fine raster.
  static bool contains(unsigned f) {
    for(unsigned i=0;i<rangeCount();++i) if(f>=range(i).first&&f<=range(i).last)return true;
    return false;
  }
  // Only frequency hints. Never hard-code serving cell identities or time.
  static constexpr unsigned tddHotCount() {return 5;}
  static constexpr unsigned hotCount() { return 18; }
  static uint16_t hot(unsigned i) {
    const uint16_t f[]={26050,26125,25850,25825,25950,18725,21475,21625,18476,18601,21200,21300,
                        26850,26650,26750,26498,26300,21450};
    static_assert(sizeof(f)/sizeof(*f)==hotCount(),"hot count");
    return f[i%hotCount()];
  }
  static uint16_t regional(unsigned index) {
    index%=count();
    if(index<hotCount())return hot(index);
    index-=hotCount();
    const ScanRange early[]={{21150,21650},{26250,26850},{18450,18750},{25725,26175}};
    for(unsigned delta=0;delta<50;delta+=25)for(auto r:early) {
      unsigned mid=((r.first+r.last)/100)*50;
      for(int k=0;k<32;++k) {
        int f=int(mid)+int(delta)+(k%2?-(k+1)/2:k/2)*50;
        bool skip=false;
        for(unsigned h=0;h<hotCount();++h)if(f==hot(h))skip=true;
        if(!skip&&f>=r.first&&f<=r.last&&index--==0)return uint16_t(f);
      }
    }
    // Cover B38 first in both remaining sweeps, including the fine raster.
    for(unsigned pass=0;pass<2;++pass)for(unsigned i=0;i<rangeCount();++i) {
      auto r=range((i+rangeCount()-1)%rangeCount());
      for(unsigned f=r.first;f<=r.last;++f) {
        if((f%50==0)!=(pass==0))continue;
        bool skip=false;
        for(unsigned h=0;h<hotCount();++h)if(f==hot(h))skip=true;
        if(f%25==0)for(auto a:early)if(f>=a.first&&f<=a.last)skip=true;
        if(!skip&&index--==0)return uint16_t(f);
      }
    }
    return 0;
  }
  static uint16_t tuningMHz(uint16_t carrier100kHz) {
    // Preserve the tested DC offset on 10 MHz integer centers. For
    // fractional centers keep both edges of a 75-RB carrier in the passband.
    const unsigned lo=(carrier100kHz%10||carrier100kHz==26300||(carrier100kHz>=25700&&carrier100kHz<26200))?
        (carrier100kHz+4)/10:carrier100kHz/10-1;
    return uint16_t(lo<1842?1842:lo);
  }
};
// EARFCN is reported only when a decoded LTE band disambiguates the carrier.
inline int earfcn(unsigned b,unsigned f){
  struct Band{unsigned id,start,end,offset;};
  static const Band ranges[]={{1,21100,21700,0},{2,19300,19900,600},{3,18050,18800,1200},
    {4,21100,21550,1950},{7,26200,26900,2750},{9,18449,18799,3800},
    {10,21100,21700,4150},{23,21800,22000,7500},{25,19300,19950,8040},
    {30,23500,23600,9770},{38,25700,26200,37750}};
  for(auto r:ranges)if(b==r.id&&f>=r.start&&f<r.end)return int(r.offset+f-r.start);
  return -1;
}
// 2026-12-28. An invalid command leaves both existing filters untouched.
inline bool parseScanCommand(const char* line,uint16_t& carrier,uint16_t& pci) {
  if(!line)return false;
  if(!strcmp(line,"AUTO")){carrier=0;pci=65535;return true;}
  const size_t n=strlen(line);
  if((n!=9&&(n<11||n>13))||line[0]!='F'||line[1]!=' ')return false;
  uint32_t f=0;
  for(unsigned i=2;i<9;++i){
    if(line[i]<'0'||line[i]>'9')return false;
    f=f*10+unsigned(line[i]-'0');
  }
  if(f%100||!CellScanPlan::contains(f/100))return false;
  unsigned id=65535;
  if(n>9){
    if(line[9]!=' ')return false;
    id=0;
    for(size_t i=10;i<n;++i){
      if(line[i]<'0'||line[i]>'9')return false;
      id=id*10+unsigned(line[i]-'0');
    }
    if(id>503)return false;
  }
  carrier=uint16_t(f/100);pci=uint16_t(id);return true;
}
} // namespace esp32_lte_time
