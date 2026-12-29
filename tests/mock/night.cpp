// SPDX-License-Identifier: GPL-3.0-only
// NOR model with one-way programming and partial writes on simulated power cuts.
#include "NightLog.h"
#include <cassert>
#include <cstdio>
#include <string>
#include <vector>
#include <iostream>
using namespace night;
struct Nor {
  std::vector<uint8_t> v;
  int remaining=-1;
  bool failRead=false;
  explicit Nor(unsigned pages=3):v(pages*Sector,255){}
  size_t size(){return v.size();}
  bool erase(size_t p){
    assert(p%Sector==0&&p+Sector<=v.size());
    memset(&v[p],255,Sector);
    return true;
  }
  bool read(size_t p,void* out,size_t n){
    assert(p+n<=v.size()&&!(p%4)&&!(n%4));
    if(failRead)return false;
    memcpy(out,&v[p],n);return true;
  }
  bool write(size_t p,const void* from,size_t n){
    assert(p+n<=v.size()&&!(p%4)&&!(n%4));
    for(unsigned i=0;i<n;++i){
      if(!remaining)return false;
      assert(v[p+i]==255);
      v[p+i]=((const uint8_t*)from)[i];
      if(remaining>0)--remaining;
    }
    return true;
  }
};
using Log=Journal<Nor>;
std::string readall(Log& l,int bad=0) {
  std::string contents;
  Summary s=l.dump([&](const char* p,size_t n){contents.append(p,n);});
  assert(s.bytes==contents.size()&&s.crc==crc32(0,contents.data(),contents.size()));
  assert(int(s.bad)==bad);
  return contents;
}
int main(int argc,char** argv){
  assert(argc==2);
  std::string mode(argv[1]);
  Nor d;
  Log l(d);
  assert(l.begin()&&readall(l)=="");
  assert(crc32(0,"123456789",9)==0xcbf43926);
  if(mode=="reset"){
    assert(l.append("one\n",4)&&l.append("two\n",4));
    Log m(d);assert(m.begin());
    for(unsigned i=0;i<3;++i)assert(readall(m)=="one\ntwo\n");
    assert(m.append("three\n",6));
    assert(readall(m)=="one\ntwo\nthree\n");
    assert(!m.append("bad",3)&&!m.append(nullptr,1));
  }else if(mode=="power"){
    for(int cut=0;cut<=16;++cut){
      Nor dev;Log a(dev);assert(a.begin());
      assert(a.append("safe\n",5));
      dev.remaining=cut;
      bool ok=a.append("packet!\n",8);
      dev.remaining=-1;
      Log b(dev);assert(b.begin());
      assert(b.append("more\n",5));
      assert(readall(b,(cut>8&&!ok)?1:0)==(ok?"safe\npacket!\nmore\n":"safe\nmore\n"));
    }
  }else if(mode=="wrap"){
    std::string line(511,'x');line+="\n";
    for(unsigned i=0;i<22;++i){line[0]=char('a'+i);assert(l.append(line.data(),line.size()));}
    assert(l.wrapped()&&l.sequence()==4);
    Log b(d);assert(b.begin());
    auto s=readall(b);
    assert(s.size()==512*15&&s[0]=='h'&&s[512*14]=='v');
  }else if(mode=="corrupt"){
    assert(l.append("a\n",2)&&l.append("b\n",2));
    d.v[24]^=1;assert(readall(l,1)=="b\n");
    d.failRead=true;
    Log m(d);assert(!m.begin()&&!m.append("x\n",2));
  }else if(mode=="long"){
    Nor dev(672);Log a(dev);assert(a.begin());
    std::string expected;
    for(unsigned i=0;i<43200;i+=10){
      std::string line="[SCAN] 2605000 kHz t="+std::to_string(i)+"s AUTO LO=2605 MHz TDD B38\n";
      if(i%60==0)line+="[EVIDENCE] "+std::string(275,'x')+"\n";
      if(i%120==0)line+="[SCHEDULE] "+std::string(300,'x')+"\n";
      expected+=line;
      for(size_t p=0;p<line.size();){
        auto n=line.find('\n',p)-p+1;
        assert(a.append(line.data()+p,n));p+=n;
      }
    }
    Log b(dev);assert(b.begin()&&!b.wrapped());assert(readall(b)==expected);
    std::cout<<expected.size()<<" bytes / "<<b.sequence()<<" pages\n";
  }else return 2;
}
