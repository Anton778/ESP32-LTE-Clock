// SPDX-License-Identifier: GPL-3.0-only
// 2026-12-30. FDD and TDD common search space, SI-RNTI only.
// 36.211 6.2.3.2, 36.212 5.3.3.1, 36.213 7.1.6.3 and 7.1.7.2.
#pragma once
#include <stdint.h>
namespace esp32_lte_time {
struct Bandwidth {
  unsigned rb, tenthsMHz, rivBits, bits1a, bits1c, gap1, gap2, group;
};
inline Bandwidth bandwidth(unsigned rb) {
  const Bandwidth sizes[]={
    {6,14,5,21,8,3,0,1},{15,30,7,22,10,8,0,2},
    {25,50,9,25,12,12,0,2},{50,100,11,27,13,27,9,3},
    {75,150,12,27,14,32,16,4},{100,200,13,28,15,48,16,4}
  };
  for(auto b:sizes)if(b.rb==rb)return b;
  return {};
}
struct SiGrant {
  unsigned first=0, count=0, gap=0, index=0, rv=0, bits=0;
  bool compact=false;
  bool selected[2][100]={}; // physical RB indices, slot 0 and slot 1
};
inline unsigned field(const uint8_t* b,unsigned i,unsigned n){
  unsigned v=0;
  while(n--)v=2*v+b[i++];
  return v;
}
// TDD 1A adds one HARQ bit and two DAI bits BEFORE padding.
// TS 36.212 Tables 5.3.3.1.2-1/2. Of 23,25,27,29,30,31 none needs padding.
inline unsigned dci1aLength(Bandwidth w,bool tdd) {
  return tdd ? 18+w.rivBits : w.bits1a;
}
inline bool siGrant(const uint8_t* b, unsigned length, unsigned rb, SiGrant& g, bool tdd=false) {
  g={};
  auto w=bandwidth(rb);
  if(!w.rb||!b||(length!=dci1aLength(w,tdd)&&length!=w.bits1c))return false;
  g.compact=length==w.bits1c;
  const bool compact=g.compact;
  if(!compact&&b[0]!=1)return false;
  const bool distributed=compact||b[1];
  const unsigned gap=distributed?(rb>=50&&b[compact?0:2+w.rivBits+8+unsigned(tdd)]?w.gap2:w.gap1):0;
  const unsigned unit=gap==0?rb:(gap==w.gap2?2*gap:2*(gap<rb-gap?gap:rb-gap));
  const unsigned vrb=rb/unit*unit;
  const unsigned step=compact?(rb<50?2u:4u):1u;
  const unsigned n=compact?vrb/step:rb;
  const unsigned src=compact?unsigned(rb>=50):2u;
  const unsigned width=compact?length-5-src:w.rivBits;
  const unsigned riv=field(b,src,width);
  if(!n||riv>=n*(n+1)/2)return false;
  unsigned first=riv%n, count=riv/n+1;
  if(first+count>vrb/step){first=n-1-first;count=n+2-count;}
  if(!count||first+count>vrb/step)return false;
  if((count-1<=n/2?n*(count-1)+first:n*(n-count+1)+n-1-first)!=riv)return false;
  g.first=first*step;g.count=count*step;g.gap=gap;
  for(unsigned v=g.first;v<g.first+g.count;++v) {
    if(!gap){g.selected[0][v]=g.selected[1][v]=true;continue;}
    const unsigned p=w.group, rows=(unit+4*p-1)/(4*p)*p;
    const unsigned nulls=4*rows-unit, i=v%unit;
    unsigned k=rows*(i%4)+i/4;
    if(nulls&&i>=unit-nulls)k=2*rows*(i%2)+i/2-rows+(i%2?0:nulls/2);
    else if(i%4>=2)k-=nulls/2;
    for(unsigned s=0;s<2;++s){
      const unsigned m=(k+s*unit/2)%unit;
      unsigned prb=v/unit*unit+m+(m<unit/2?0:gap-unit/2);
      if(prb>=rb||g.selected[s][prb])return false;
      g.selected[s][prb]=true;
    }
  }
  g.index=field(b,src+width,5);
  if(compact){
    const unsigned sizes[]={40,56,72,120,136,144,176,208,224,256,280,296,328,336,392,488,
      552,600,632,696,776,840,904,1000,1064,1128,1224,1288,1384,1480,1608,1736};
    g.bits=sizes[g.index];
  }else{
    const unsigned sizes2[]={32,56,72,104,120,144,176,224,256,296,328,376,440,488,
      552,600,632,696,776,840,904,1000,1064,1128,1192,1256,1480};
    const unsigned sizes3[]={56,88,144,176,208,224,256,328,392,456,
      504,584,680,744,840,904,968,1064,1160,1288,1384,1480,1608,1736,1800,1864,2216};
    g.rv=field(b,src+width+9+unsigned(tdd),2);
    const bool three=b[src+width+12+unsigned(tdd)]!=0;
    if(g.index>=27)return false;
    g.bits=three?sizes3[g.index]:sizes2[g.index];
  }
  return true;
}
}
