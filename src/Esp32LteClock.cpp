// SPDX-License-Identifier: GPL-3.0-only
// Modified 2026-12-27: LTE clock with SIB16/SIB8 and diagnostic reports.
#include "Esp32LteClock.h"
#include "LteTimeClock.h"
#include <cmath>
#include <cstring>
#include <algorithm>

namespace esp32_lte_time {
namespace {
void serviceClockDecoder() { delay(1); }
}
bool Esp32LteClock::expired() const { return stopped()||esp_timer_get_time()>=deadline_||(cellDeadline_&&esp_timer_get_time()>=cellDeadline_); }
void Esp32LteClock::report(ClockStatus s) { status_=s;if(progress_)progress_(s,evidence_); }

bool Esp32LteClock::capture(const uint32_t*& words,uint64_t& stamp,uint64_t target) {
  if(expired())return false;
  auto result=radio_.captureRawView(words,esp32_lte_raw::Receiver::MaxRawSamples,&stamp,target);
  ++evidence_.captures;
  if(result.error!=esp32_lte_raw::Error::None) {
    ++evidence_.failedCaptures; evidence_.radioError=uint8_t(result.error); return false;
  }
  // Re-arm flat ADC captures; never search a sentinel/constant word stream.
  bool varying=false;
  for(unsigned j=5;j<result.count;++j)if((words[j]&0xfffff)!=(words[4]&0xfffff)){varying=true;break;}
  if(!varying){
    radio_.end();delay(2);
    esp32_lte_raw::Config config;config.tuningMHz=activeTuningMHz_;config.gainIndex=config_.gainIndex;
    config.minimalWifiBuffers=true;
    ++evidence_.failedCaptures;
    if(!radio_.begin(config)) {evidence_.radioError=uint8_t(radio_.lastError());report(ClockStatus::RadioError);}
  }
  if(varying){
    // Wideband ADC power relative to full-scale complex I/Q, uncalibrated.
    double sum=0;unsigned n=0;
    for(unsigned j=4;j<result.count;j+=16){
      int i=(words[j]>>10)&1023,q=words[j]&1023;
      if(i>=512)i-=1024;
      if(q>=512)q-=1024;
      sum+=i*i+q*q;++n;
    }
    evidence_.adcDbfs=float(10*std::log10(std::max(1.,sum)/(n*524288.)));
  }
  return varying;
}

bool Esp32LteClock::scheduled(const uint32_t*& words,uint64_t& stamp,unsigned period,
                              unsigned remainder,unsigned subframe,unsigned& capturedSfn,bool syncCapture) {
  if(expired()||!period||period>512||remainder>=period||subframe>9)return false;
  int64_t now=esp_timer_get_time();
  int64_t n=int64_t(std::ceil((double(now)+100000-phase_-subframe*period_/10)/period_));
  while((sfn_+n)%period!=remainder)++n;
  // Shift only tracking snapshots, never a full PDSCH subframe.
  int64_t target=int64_t(std::llround(phase_+n*period_+subframe*period_/10-8));
  if(evidence_.tdd&&syncCapture)target+=400;
  while(target-esp_timer_get_time()>2500000){if(expired())return false;delay(20);}
  capturedSfn=unsigned((sfn_+n)%1024);
  return capture(words,stamp,uint64_t(target));
}

bool Esp32LteClock::acquire(const uint32_t* words,uint64_t stamp,Sync candidate) {
  evidence_.mibHits=0;
  evidence_.sib1Captures=evidence_.sib1Dci=evidence_.sib1Supported=evidence_.sib1Crc=0;
  report(ClockStatus::Acquiring);
  phase_=double(stamp)+candidate.frameOffsetUs;period_=10000.2459;
  carrier_=activeCarrierHz_+candidate.carrierCorrectionHz;
  double firstTime=0;unsigned firstSfn=0;
  for(unsigned attempt=0;attempt<24&&!expired();++attempt){
    // Bound weak hypotheses during automatic sweeps. Retain the full budget
    // for a valid MIB or a manually selected PCI, including the second MIB.
    if(!firstTime && attempt>=(config_.scheduleAttempts<5?5u:10u) && config_.autoScan && config_.onlyPci==65535)break;
    Mib mib=rf_.readMib(candidate);
    evidence_.pssScore=candidate.pssScore;evidence_.sssScore=candidate.sssScore;
    evidence_.carrierCorrectionHz=float(carrier_-activeCarrierHz_);
    if(attempt%4==0)report(ClockStatus::Acquiring);
    if(mib.valid){
      ++evidence_.mibs;++evidence_.mibHits;
      if (!firstTime) {
        evidence_.profile=mib;report(ClockStatus::MibRead);
        if (!rf_.configureCell(mib)) {report(ClockStatus::UnsupportedCell);return false;}
      } else if (!rf_.sameCellProfile(mib)) return false;
      double observed=double(stamp)+candidate.frameOffsetUs;
      if(firstTime){
        double fitted=0;
        if(fitFramePeriod(firstTime,firstSfn,observed,mib.sfn,fitted)){
          phase_=observed;period_=fitted;sfn_=mib.sfn;
          evidence_.framePeriodUs=period_;evidence_.sfn=sfn_;
          report(ClockStatus::FrameLocked);return true;
        }
      }
      firstTime=observed;firstSfn=mib.sfn;
    }
    // A PSS/SSS phase is enough to target another subframe zero, but not UTC.
    int64_t now=esp_timer_get_time();
    int64_t n=int64_t(std::ceil((double(now)+100000-phase_)/period_));
    // TDD: a 1.024 ms capture at +392 us contains PBCH (slot 1),
    // SSS (last symbol) and PSS (third symbol of the next subframe).
    uint64_t target=uint64_t(std::llround(phase_+n*period_-8))+(evidence_.tdd?400:0);
    if(!capture(words,stamp,target)){candidate.found=false;continue;}
    candidate=rf_.acquire(words,esp32_lte_raw::Receiver::MaxRawSamples,
                           carrier_-activeTuningMHz_*1000000.0,pci_,0,false);
    if(!candidate.found||candidate.subframe!=0)continue;
    phase_=double(stamp)+candidate.frameOffsetUs;
    carrier_+=candidate.carrierCorrectionHz;
  }
  return false;
}

bool Esp32LteClock::track() {
  for(unsigned attempt=0;attempt<6&&!expired();++attempt){
    const uint32_t* words=nullptr;uint64_t stamp=0;unsigned expected=0;
    unsigned sf=attempt%2?5:0;
    if(!scheduled(words,stamp,2,0,sf,expected,true))continue;
    Sync sync=rf_.acquire(words,esp32_lte_raw::Receiver::MaxRawSamples,
                          carrier_-activeTuningMHz_*1000000.0,pci_,0,false);
    if(!sync.found||sync.subframe!=sf)continue;
    double observed=double(stamp)+sync.frameOffsetUs;
    int64_t n=int64_t(std::llround((observed-phase_)/period_));
    if(std::fabs(observed-(phase_+n*period_))>80)continue;
    Mib mib=rf_.readMib(sync);
    if(mib.valid){
      ++evidence_.mibs;
      if(!rf_.sameCellProfile(mib)||mib.sfn!=expected)return false;
    }
    phase_=observed;sfn_=uint16_t(expected);carrier_+=sync.carrierCorrectionHz;
    evidence_.sfn=sfn_;return true;
  }
  return false;
}

// 2026-12-28. Tune a new RF window only after lock. Tracking and the
// next SI attempt both use the same LO and fresh samples, never a cached DCI.
bool Esp32LteClock::selectEdge(int side) {
  if(!config_.autoScan||evidence_.profile.resourceBlocks!=100||!side||expired())return false;
  const int target=int(std::llround(activeCarrierHz_/1e6))+side*3;
  if(target<esp32_lte_raw::MinimumTuningMHz||target>2800||target==activeTuningMHz_)return false;
  if(!radio_.tune(uint16_t(target))){
    evidence_.radioError=uint8_t(radio_.lastError());report(ClockStatus::RadioError);return false;
  }
  activeTuningMHz_=evidence_.tuningMHz=uint16_t(target);
  evidence_.edgeSide=int8_t(side);
  report(ClockStatus::Passband);
  return true;
}

bool Esp32LteClock::receiveTime(const uint32_t* words,uint64_t stamp,Sync found) {
  if(!acquire(words,stamp,found)){
    if(status_!=ClockStatus::UnsupportedCell&&status_!=ClockStatus::RadioError&&!stopped())
      report(ClockStatus::MibNotConfirmed);
    return false;
  }
  auto& schedule=evidence_.schedule;
  bool hasSchedule=false;
  // Retune after MIB lock for an integer-centred wide channel if needed.
  // track() re-estimates phase before using the first new capture.
  if(config_.autoScan&&evidence_.profile.resourceBlocks>50&&
     std::fabs(activeCarrierHz_-activeTuningMHz_*1000000.)>500000.){
    unsigned center=unsigned(std::llround(activeCarrierHz_/1e6));
    if(!radio_.tune(center)){evidence_.radioError=uint8_t(radio_.lastError());report(ClockStatus::RadioError);return false;}
    activeTuningMHz_=evidence_.tuningMHz=uint16_t(center);
  }
  if(config_.edgeMode==EdgeMode::Low||config_.edgeMode==EdgeMode::High)
    selectEdge(config_.edgeMode==EdgeMode::Low?-1:1);
  const unsigned budget=evidence_.tdd?std::max(5u,unsigned(config_.scheduleAttempts)):config_.scheduleAttempts;
  for(unsigned attempt=0;attempt<budget&&!expired();++attempt){
    report(ClockStatus::ReadingSchedule);
    // A recent CRC-fitted anchor can still target a CRC-checked SI window
    // when a tracking snapshot fades. Abandon it after a bounded interval.
    if(!track()&&esp_timer_get_time()-int64_t(phase_)>10000000)break;
    unsigned frame=0;
    if(!scheduled(words,stamp,2,0,5,frame))continue;
    auto r=receiveSi(words,frame,5,0);
    ++evidence_.sib1Captures;
    if(rf_.grantsSeen)++evidence_.sib1Dci;
    if(rf_.grants)++evidence_.sib1Supported;
    if(r!=Result::Ok){
      if(config_.edgeMode==EdgeMode::Auto&&attempt+1<budget&&rf_.edgeHint)
        selectEdge(rf_.edgeHint);
      continue;
    }
    ++evidence_.sib1Crc;
    r=parseSib1Schedule(evidence_.packet,evidence_.packetBytes,schedule);
    if((r==Result::Ok||r==Result::NoTime)&&
       (evidence_.tdd!=(schedule.tddConfig!=UnknownTdd) ||
        (evidence_.tdd&&(schedule.band!=38 || phichMi(schedule.tddConfig,5)!=rf_.lastMi))))
      r=Result::MalformedRrc;
    evidence_.issue=r;
    if(r==Result::Ok||r==Result::NoTime) {
      rf_.setDuplex(evidence_.tdd,schedule.tddConfig);
      evidence_.cellId=schedule.cellId;
      evidence_.band=schedule.band; evidence_.hasSib8=schedule.hasSib8;
      evidence_.hasSib16=schedule.hasSib16;
      report(ClockStatus::ScheduleRead);
    }
    if(r==Result::NoTime){
      if(config_.extraSi)readExtra(schedule);
      report(ClockStatus::NoBroadcast);return false;
    }
    if(r==Result::Ok){hasSchedule=true;timeScheduleFound_=true;break;}
  }
  if(!hasSchedule){report(ClockStatus::SiNotRead);return false;}
  if(schedule.hasSib16) {
    SiSchedule preferred=schedule;
    preferred.startMs=schedule.start16; preferred.periodFrames=schedule.period16;
    int64_t end=cellDeadline_;
    if(schedule.hasSib8) cellDeadline_=esp_timer_get_time()+(end-esp_timer_get_time())/2;
    if(readTimeBlock(preferred,16))return true;
    cellDeadline_=end;
  }
  if(schedule.hasSib8&&!expired()&&readTimeBlock(schedule,8))return true;
  if(config_.extraSi)readExtra(schedule);
  return false;
}

// Copy public CRC-checked transport bytes before the radio buffer is reused.
Result Esp32LteClock::receiveSi(const uint32_t* words,unsigned frame,unsigned sf,unsigned number) {
  auto& e=evidence_;
  size_t bytes=0;
  e.transport=rf_.readSystem(words,esp32_lte_raw::Receiver::MaxRawSamples,
      carrier_-activeTuningMHz_*1000000.,pci_,sf,e.packet,bytes);
  e.mi=uint8_t(rf_.lastMi);
  e.siFrame=uint16_t(frame);e.subframe=uint8_t(sf);e.siNumber=uint8_t(number);
  e.packetBytes=uint8_t(bytes);
  e.cpScore=rf_.cpScore;e.timingSample=rf_.timingStart;e.residualHz=rf_.appliedCfoHz;
  e.carrierCorrectionHz=float(carrier_-activeCarrierHz_);
  e.assignedBits=rf_.assignedBits;e.coveredBins=rf_.coveredBins;e.assignedBins=rf_.assignedBins;
  e.gridBins=rf_.visibleBins;e.localized=rf_.localized;e.distributed=rf_.distributed;e.compact=rf_.compact;
  e.controlSymbols=rf_.ctrlSymbols;e.aggregation=rf_.aggregationLevel;e.mcs=rf_.mcs;
  e.format1c=rf_.format1c;e.firstRb=rf_.firstRb;e.rbCount=rf_.rbCount;e.gap=rf_.gap;e.rv=rf_.redundancy;
  report(ClockStatus::Transport);
  return e.transport;
}
void Esp32LteClock::readExtra(const SiSchedule& s) {
  // Optional survey of the other announced windows, bounded by the same
  // deadline. These payloads are diagnostics only and cannot set UTC.
  for(unsigned i=0;i<s.entries&&!expired();++i){
    const unsigned start=i*s.windowMs,period=s.periods[i];
    if(start+s.windowMs>10*period)continue;
    if((s.hasSib16&&s.start16==start)||(s.hasSib8&&s.startMs==start))continue;
    evidence_.siNumber=uint8_t(i+1);report(ClockStatus::ExtraSi);
    unsigned slot=0;
    unsigned tried=0;
    while(tried<3&&slot<s.windowMs&&!expired()){
      const uint32_t* words=nullptr;uint64_t stamp=0;unsigned frame=0;
      const unsigned pos=start+unsigned(siWindowOffset(s.windowMs,slot?2*slot-1:0));
      ++slot;
      if(pos%10==5&&(pos/10)%2==0)continue; // SIB1 takes precedence.
      if(evidence_.tdd&&!fullDownlink(s.tddConfig,pos%10))continue;
      ++tried;
      if(!track()&&esp_timer_get_time()-int64_t(phase_)>10000000)return;
      if(!scheduled(words,stamp,period,pos/10,pos%10,frame))continue;
      if(receiveSi(words,frame,pos%10,i+1)==Result::Ok)break;
      if(config_.edgeMode==EdgeMode::Auto&&rf_.edgeHint&&selectEdge(rf_.edgeHint))--slot;
    }
  }
}

bool Esp32LteClock::readTimeBlock(const SiSchedule& schedule, unsigned source) {
  const uint32_t* words=nullptr;
  uint64_t stamp=0;
  const auto* payload=evidence_.packet;
  evidence_.source=source;
  evidence_.issue=Result::CrcFailed;
  unsigned slot=0;
  for(unsigned attempt=0;attempt<std::max(16u,2u*schedule.windowMs)&&!expired();++attempt){
    const int offset=siWindowOffset(schedule.windowMs,slot++);
    if(offset<0){report(ClockStatus::UnsupportedCell);return false;}
    unsigned frame=0,position=schedule.startMs+unsigned(offset);
    if(position%10==5&&(position/10)%2==0)continue;
    if(evidence_.tdd&&!fullDownlink(schedule.tddConfig,position%10))continue;
    report(ClockStatus::ReadingTime);
    if(!track()&&esp_timer_get_time()-int64_t(phase_)>10000000)break;
    if(!scheduled(words,stamp,schedule.periodFrames,position/10,position%10,frame))continue;
    auto r=receiveSi(words,frame,position%10,1+schedule.startMs/schedule.windowMs);
    const size_t bytes=evidence_.packetBytes;
    if(r!=Result::Ok){
      if(config_.edgeMode==EdgeMode::Auto&&rf_.edgeHint&&selectEdge(rf_.edgeHint))--slot;
      continue;
    }
    UtcTime utc;
    uint64_t raw=0;
    Result converted=Result::InvalidInput;
    if(source==16) {
      Sib16Time t;
      r=parseSib16(payload,bytes,t);evidence_.time16=t;
      if(r==Result::Ok){raw=t.ticks;converted=toUtc(t,utc);}
    } else {
      Sib8Time t;
      r=parseSib8(payload,bytes,t);evidence_.time8=t;
      if(r==Result::Ok){raw=t.ticks;converted=toUtc(t,utc);}
    }
    evidence_.issue=r;
    if(r==Result::NoTime){report(ClockStatus::NoField);return false;}
    if(r!=Result::Ok)continue;
    // A year before commercial LTE is an invalid live observation.
    if(converted!=Result::Ok||utc.unixUs<1262304000000000LL){
      evidence_.issue=converted==Result::Ok?Result::InvalidInput:converted;
      report(ClockStatus::ConversionError);return false;
    }
    evidence_.issue=Result::InvalidReference;
    int64_t reference=0;
    if(sib8ReferenceUptime(schedule,frame,position%10,stamp,rf_.timingStart,period_,reference)!=Result::Ok)continue;
    evidence_.utc=utc;evidence_.rawTicks=raw;evidence_.referenceUptimeUs=reference;
    evidence_.utcAtReferenceUs=utc.unixUs;evidence_.timingSample=rf_.timingStart;
    evidence_.timePayloadBytes=uint8_t(bytes);
    std::memcpy(evidence_.timePayload,payload,bytes);
    // Decode delay is accounted for by the same boot's monotonic clock.
    if(expired()||!setUtcFromBoundary(utc,reference,config_.maxObservationAgeUs))continue;
    evidence_.issue=Result::Ok;
    report(ClockStatus::Synced);return true;
  }
  report(ClockStatus::TimeNotRead);
  return false;
}

bool Esp32LteClock::sync(uint32_t timeoutMs,const ClockConfig& config,ClockProgress progress) {
  radio_.end();config_=config;progress_=progress;evidence_={};cellDeadline_=0;
  if((config.onlyPci!=65535&&(!config.only100kHz||config.onlyPci>503||!config.autoScan))||
     (config.only100kHz&&!CellScanPlan::contains(config.only100kHz))||!timeoutMs||timeoutMs>3600000||!config.maxObservationAgeUs||
     !config.capturesPerFrequency||config.capturesPerFrequency>32||
     !config.cellTimeoutMs||config.cellTimeoutMs>3600000||
     !config.cellAttempts||config.cellAttempts>8||!config.scheduleAttempts||config.scheduleAttempts>32||
     (!config.autoScan&&(!std::isfinite(config.carrierHz)||
       std::fabs(config.carrierHz-config.tuningMHz*1000000.0)>6000000||
       config.pcis[0]>503||config.pcis[1]>503))){
    report(ClockStatus::RadioError);return false;
  }
  deadline_=esp_timer_get_time()+int64_t(timeoutMs)*1000;
  auto advance=[&](){
    if(config.hotOnly)hotCursor_=(hotCursor_+1)%CellScanPlan::hotCount();
    else if(config.regionalFirst&&revisit_){revisit_=false;++revisits_;}
    else{
      scanCursor_=(scanCursor_+1)%CellScanPlan::count();
      // Periodically revisit B38 while preserving progress through the raster.
      revisit_=config.regionalFirst && scanCursor_ && scanCursor_%40==0;
    }
  };
  auto selectFrequency=[&](){
    const uint16_t f=config.only100kHz?config.only100kHz:config.hotOnly?CellScanPlan::hot(hotCursor_):
      (config.regionalFirst?(revisit_?CellScanPlan::hot(revisits_%CellScanPlan::tddHotCount()):
        CellScanPlan::regional(scanCursor_)):CellScanPlan::frequency(scanCursor_));
    activeCarrierHz_=config.autoScan?double(f)*100000:config.carrierHz;
    activeTuningMHz_=config.autoScan?CellScanPlan::tuningMHz(f):config.tuningMHz;
    evidence_.carrier100kHz=uint16_t(std::llround(activeCarrierHz_/100000));
    evidence_.tdd=band38(evidence_.carrier100kHz);
    evidence_.tuningMHz=activeTuningMHz_;++evidence_.scanVisits;
    evidence_.pci=65535;evidence_.sfn=0;evidence_.cellId=0;
    evidence_.pssScore=evidence_.sssScore=evidence_.carrierCorrectionHz=0;
  };
  selectFrequency();
  esp32_lte_raw::Config radioConfig;
  radioConfig.tuningMHz=activeTuningMHz_;radioConfig.gainIndex=config.gainIndex;
  radioConfig.minimalWifiBuffers=true;
  if(!rf_.reserve()){evidence_.allocationFailure=rf_.allocationFailure;report(ClockStatus::NoMemory);return false;}
  if(!radio_.begin(radioConfig)){
    evidence_.radioError=uint8_t(radio_.lastError());rf_.release();report(ClockStatus::RadioError);return false;
  }
  rf_.service=serviceClockDecoder;
  rf_.cancelled=[](void* context){
    auto* self=static_cast<Esp32LteClock*>(context);
    if(self->config_.poll)self->config_.poll();
    return self->expired();
  };
  rf_.cancelContext=this;
  unsigned dwell=0,excludedCount=0,attemptedCount=0;
  uint16_t excluded[32]={};
  uint16_t attemptedPci[32]={};
  uint8_t attempts[32]={};
  while(!stopped()&&esp_timer_get_time()<deadline_){
    cellDeadline_=0;
    if(config.autoScan&&dwell>=config.capturesPerFrequency){
      if(!config.only100kHz)advance();
      selectFrequency();
      dwell=0;excludedCount=0;attemptedCount=0;
      std::memset(attempts,0,sizeof(attempts));
      if(!radio_.tune(activeTuningMHz_)){
        evidence_.radioError=uint8_t(radio_.lastError());
        radio_.end();rf_.release();report(ClockStatus::RadioError);return false;
      }
    }
    report(ClockStatus::Searching);
    const uint32_t* words=nullptr;uint64_t stamp=0;
    ++dwell;
    if(!capture(words,stamp))continue;
    for(unsigned candidateIndex=0;candidateIndex<(config.autoScan?1u:2u)&&!expired();++candidateIndex){
      rf_.setDuplex(evidence_.tdd);
      Sync found;
      if(config.autoScan){
        found=rf_.discover(words,esp32_lte_raw::Receiver::MaxRawSamples,
                          activeCarrierHz_-activeTuningMHz_*1000000.0,excluded,excludedCount,config.onlyPci);
      }else{
        found=rf_.acquire(words,esp32_lte_raw::Receiver::MaxRawSamples,
                         activeCarrierHz_-activeTuningMHz_*1000000.0,config.pcis[candidateIndex],0,true);
      }
      evidence_.rawStable=rf_.rawStable;
      evidence_.pssScore=rf_.pssPeak;evidence_.sssScore=rf_.sssPeak;
      if(!found.found)continue;
      pci_=found.pci;evidence_.pci=pci_;++evidence_.discoveredCells;
      unsigned slot=0;
      for(;slot<attemptedCount;++slot)if(attemptedPci[slot]==pci_)break;
      if(slot==attemptedCount&&attemptedCount<32)attemptedPci[attemptedCount++]=pci_;
      if(slot<32)++attempts[slot];
      evidence_.cellId=0;
      evidence_.schedule={};evidence_.issue=Result::Ok;
      evidence_.profile={};evidence_.source=0;evidence_.band=0;
      evidence_.hasSib8=evidence_.hasSib16=false;
      timeScheduleFound_=false;
      evidence_.pssScore=found.pssScore;evidence_.sssScore=found.sssScore;
      cellDeadline_=esp_timer_get_time()+int64_t(config.cellTimeoutMs)*1000;
      const uint16_t searchLo=activeTuningMHz_;
      evidence_.edgeSide=0;
      if(receiveTime(words,stamp,found)){
        cellDeadline_=0;radio_.end();rf_.release();return true;
      }
      // Do not leak a shifted SI passband into discovery of the next PCI.
      if(evidence_.edgeSide&&activeTuningMHz_!=searchLo&&!stopped()){
        if(!radio_.tune(searchLo)){
          evidence_.radioError=uint8_t(radio_.lastError());report(ClockStatus::RadioError);
          radio_.end();rf_.release();return false;
        }
        activeTuningMHz_=evidence_.tuningMHz=searchLo;evidence_.edgeSide=0;
      }
      ++evidence_.rejectedCells;
      if(config.autoScan){
        const bool reject=status_==ClockStatus::UnsupportedCell||status_==ClockStatus::NoBroadcast||timeScheduleFound_||slot>=32||
                          attempts[slot]>=config.cellAttempts;
        if(reject){
          if(excludedCount<32)excluded[excludedCount++]=pci_;
          // A cell that advertised time but exhausted its SI attempts must
          // yield to another PCI, rather than consuming every retry budget.
          if(config.onlyPci!=65535)dwell=config.capturesPerFrequency;
          else if(timeScheduleFound_)dwell=0;
        }
        else if(evidence_.mibHits)dwell=0; // Do not restart the dwell for a PSS-only hypothesis.
      }
      cellDeadline_=0;
      break; // Acquisition replaced the borrowed raw sample lease.
    }
    delay(13);delayMicroseconds(esp_random()%5000);
  }
  // Resume at the next frequency after a timed-out dwell on a later sync().
  if(config.autoScan&&!config.only100kHz&&!stopped())advance();
  cellDeadline_=0;radio_.end();rf_.release();report(ClockStatus::TimedOut);return false;
}
} // namespace esp32_lte_time
