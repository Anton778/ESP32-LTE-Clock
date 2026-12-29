// SPDX-License-Identifier: GPL-3.0-only
// One writer, flash NOR, no heap. An occupied sector is never resumed after
// reset: a torn line cannot cause a second write to programmed flash bits.
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>

namespace night {
inline uint32_t crc32(uint32_t previous, const void* input, size_t length) {
  uint32_t state=~previous;
  const uint8_t* p=static_cast<const uint8_t*>(input);
  while(length--){
    state^=*p++;
    for(int k=0;k<8;++k)state=(state>>1)^((0u-(state&1u))&0xedb88320u);
  }
  return ~state;
}
struct Summary {
  uint32_t bytes=0, lines=0, crc=0, bad=0;
};
constexpr size_t Sector=4096, MaxLine=512;
template<class Device> class Journal {
  static constexpr uint32_t Magic=0x31474F4C; // LOG1
  struct Header { uint32_t magic, seq, inverse, crc; };
  struct Record { uint16_t size, inverse; uint32_t crc; };
  static_assert(sizeof(Header)==16 && sizeof(Record)==8,"record layout");
  Device& device;
  uint32_t sectors=0, newest=0;
  size_t used=Sector;
  bool healthy=false;
  alignas(4) char buffer[MaxLine];
  static bool valid(const Header& h){
    return h.magic==Magic && h.seq && h.inverse==~h.seq && h.crc==crc32(0,&h,12);
  }
  size_t base(uint32_t seq) const {return ((seq-1)%sectors)*Sector;}
  bool rotate(){
    if(newest==UINT32_MAX)return false;
    const size_t addr=base(newest+1);
    Header h={Magic,newest+1,~(newest+1),0};
    h.crc=crc32(0,&h,12);
    if(!device.erase(addr)||!device.write(addr,&h,sizeof h))return false;
    newest=h.seq;
    used=sizeof h;
    return true;
  }
 public:
  explicit Journal(Device& d):device(d){}
  uint32_t sequence() const {return newest;}
  bool wrapped() const {return newest>sectors;}
  bool ready() const {return healthy;}
  bool begin(){
    sectors=device.size()/Sector;
    newest=0; used=Sector; healthy=false;
    if(sectors<2)return false;
    for(uint32_t k=0;k<sectors;++k){
      Header h;
      if(!device.read(k*Sector,&h,sizeof h))return false;
      if(valid(h)&&base(h.seq)==k*Sector&&h.seq>newest)newest=h.seq;
    }
    return healthy=true;
  }
  bool append(const char* line,size_t len){
    if(!healthy||!line||!len||len>MaxLine||line[len-1]!='\n')return false;
    const size_t padded=(len+3)&~size_t(3);
    if(used+sizeof(Record)+padded>Sector&&!rotate())return healthy=false;
    const size_t addr=base(newest)+used;
    Record r={uint16_t(len),uint16_t(~len),crc32(0,line,len)};
    memcpy(buffer,line,len);
    memset(buffer+len,0xff,padded-len);
    // Program the payload first. A valid record header commits the line.
    if(!device.write(addr+sizeof r,buffer,padded)||!device.write(addr,&r,sizeof r))
      return healthy=false;
    used+=sizeof r+padded;
    return true;
  }
  template<class Output> Summary dump(Output emit){
    Summary total;
    if(!sectors){total.bad=1;return total;}
    const uint32_t first=newest>sectors?newest-sectors+1:1;
    for(uint32_t seq=first;seq&&seq<=newest;++seq){
      Header h;
      size_t addr=base(seq);
      if(!device.read(addr,&h,sizeof h)||!valid(h)||h.seq!=seq){++total.bad;continue;}
      for(size_t pos=sizeof h;pos+sizeof(Record)<=Sector;){
        Record r;
        if(!device.read(addr+pos,&r,sizeof r)){++total.bad;break;}
        if(r.size==0xffff && r.inverse==0xffff && r.crc==UINT32_MAX)break;
        const size_t n=r.size,padded=(n+3)&~size_t(3);
        pos+=sizeof r;
        if(!n||n>MaxLine||r.inverse!=uint16_t(~n)||pos+padded>Sector){
          ++total.bad;break; // size cannot be trusted, try the next sector
        }
        if(!device.read(addr+pos,buffer,padded)||crc32(0,buffer,n)!=r.crc||buffer[n-1]!='\n'){
          ++total.bad;
        }else{
          total.crc=crc32(total.crc,buffer,n);
          total.bytes+=n;
          ++total.lines;
          emit(buffer,n);
        }
        pos+=padded;
      }
    }
    return total;
  }
};
} // namespace night
