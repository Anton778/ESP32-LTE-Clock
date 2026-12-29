// SPDX-License-Identifier: GPL-3.0-only
// Run the firmware's sync state machine against isolated host-side test samples.
// The mocked timer advances on each capture and the clock setter only records a value.
#include "Esp32LteClock.h"
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>
#include <cmath>

int64_t mockNowUs=1000000, mockSetUs=0;
static unsigned cursor=0;
static bool edge=false, timeEdge=false,tdd=false;
static unsigned lo=0, edgeLo=0, shifts=0, offBand=0;
static bool cancel=false,locked=false,scheduled=false,absent=false;
namespace esp32_lte_raw {
bool Receiver::begin(const Config& config){
  lo=config.tuningMHz;
  return tdd?lo==2605:edge?lo==2650:lo==2129||lo==1872;
}
void Receiver::end(){}
bool Receiver::tune(uint16_t f){
  if(!edge)return false;
  lo=f;
  if(f!=2650){edgeLo=f;++shifts;}
  return true;
}
CaptureResult Receiver::captureRawView(const uint32_t*& output,size_t n,uint64_t* stamp,uint64_t target) {
  static uint32_t buf[Receiver::MaxRawSamples];
  const uint64_t times[]={1000000,1500000,2000000,2505003,3020000,(edge&&!timeEdge)?3525003:3580003,4080000,4860003};
  if(cursor>=(timeEdge?8u:6u)||n!=Receiver::MaxRawSamples)std::abort();
  *stamp=times[cursor]+(tdd&&(cursor==0||cursor==1||cursor==2||cursor==4)?400:0);
  if(cursor&&std::abs(int64_t(*stamp)-int64_t(target))>30)std::abort();
  std::ifstream f(std::to_string(cursor++)+".u32",std::ios::binary);
  if(!f.read(reinterpret_cast<char*>(buf),sizeof(buf)))std::abort();
  output=buf;mockNowUs=int64_t(*stamp)+398000;
  CaptureResult r;r.count=n;return r;
}
}
using namespace esp32_lte_time;
void observe(ClockStatus s,const ClockEvidence& e){
  if(edge&&s==ClockStatus::Transport&&e.transport==Result::OutsidePassband)++offBand;
  if(edge&&s==ClockStatus::Searching&&absent)cancel=true;
  if(edge&&s==ClockStatus::SiNotRead)cancel=true;
  if(s==ClockStatus::FrameLocked)locked=true;
  if(s==ClockStatus::ScheduleRead)scheduled=true;
  if(s==ClockStatus::NoBroadcast){absent=true;cancel=!edge;}
  if(s==ClockStatus::UnsupportedCell||s==ClockStatus::TimeNotRead||s==ClockStatus::MibNotConfirmed)cancel=true;
}
int main(int argc,char** argv){
  if(argc!=2&&argc!=3)return 2;
  Esp32LteClock clock;
  ClockConfig cfg;cfg.only100kHz=argc==3?18725:21300;cfg.cancel=&cancel;
  if(argc==3&&std::string(argv[2]).find("edge")==0){
    edge=true;cfg.only100kHz=26498;cfg.scheduleAttempts=2;
    const auto name=std::string(argv[2]);
    timeEdge=name=="edgeTime";
    if(name=="edgeLow")cfg.edgeMode=EdgeMode::Low;
    if(name=="edgeHigh")cfg.edgeMode=EdgeMode::High;
    if(name=="edgeCenter"){cfg.edgeMode=EdgeMode::Center;cfg.scheduleAttempts=1;}
  }
  if(argc==3&&std::string(argv[2])=="tdd"){
    tdd=true;cfg.only100kHz=0;cfg.regionalFirst=true;
  }
  cfg.onlyPci=uint16_t(std::atoi(argv[1]));
  bool ok=clock.sync(30000,cfg,observe);
  const auto& e=clock.evidence();
  if(edge){
    std::printf("[%u,%u,%u,%u,%u,%u,%u,%u,%u,%lld]\n",cursor,unsigned(locked),unsigned(scheduled),
       unsigned(absent),offBand,shifts,edgeLo,lo,unsigned(ok),(long long)mockSetUs);
    return 0;
  }
  std::printf("[%u,%u,%u,%u,%u,%u,%u,%u,%u,%lld,%lld]\n",unsigned(ok),cursor,
       unsigned(locked),unsigned(scheduled),unsigned(absent),unsigned(e.pci),unsigned(e.profile.ports),
       unsigned(e.sib1Crc),unsigned(e.source),(long long)e.utcAtReferenceUs,(long long)mockSetUs);
}
