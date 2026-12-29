// SPDX-License-Identifier: GPL-3.0-only
// Modified 2026-12-27: time-source reporting and optional frequency filter.
#pragma once
#include "detail/Esp32RawRx.h"
#include "LteRfDecoder.h"
#include "LteCellScan.h"

namespace esp32_lte_time {
enum class ClockStatus : uint8_t { Idle, Searching, Acquiring, ReadingSchedule, ReadingTime,
                                  Synced, TimedOut, RadioError, UnsupportedCell, ConversionError, NoMemory,
                                  MibRead, ScheduleRead, NoBroadcast, SiNotRead, NoField, TimeNotRead, FrameLocked, MibNotConfirmed, Transport, ExtraSi, Passband };
enum class EdgeMode : uint8_t { Auto, Center, Low, High };
struct ClockConfig {
  // Default: scan reachable FDD ranges and B38 TDD and discover PCI from PSS/SSS.
  bool autoScan = true;
  bool regionalFirst = false;
  bool hotOnly=false, extraSi=false;
  uint8_t scheduleAttempts=10;
  void (*poll)()=nullptr;
  uint16_t only100kHz = 0;
  uint16_t onlyPci = 65535; // Optional PCI match on a single carrier.
  const bool* cancel = nullptr; // Changed by the progress hook on the same thread.
  uint8_t capturesPerFrequency = 24;
  uint32_t cellTimeoutMs = 180000;
  uint8_t cellAttempts = 3;
  // Optional legacy/manual mode: set autoScan=false to use these hints.
  uint16_t tuningMHz = 0;
  double carrierHz = 0;
  uint16_t pcis[2] = {0,0};
  uint8_t gainIndex = 68;
  uint64_t maxObservationAgeUs = 120000000;
  EdgeMode edgeMode=EdgeMode::Auto; // automatic frequency plan, 100 RB only
};
struct ClockEvidence {
  uint32_t scanVisits = 0, failedCaptures = 0;
  uint16_t mibHits = 0, sib1Captures = 0, sib1Dci = 0, sib1Supported = 0, sib1Crc = 0;
  uint16_t source = 0;
  uint8_t band = 0;
  bool hasSib8 = false, hasSib16 = false;
  Mib profile;
  SiSchedule schedule;
  uint16_t siFrame=0,gridBins=0,assignedBits=0;
  uint16_t assignedBins=0,coveredBins=0;
  int8_t edgeSide=0;
  uint8_t siNumber=0,subframe=0,controlSymbols=0,aggregation=0,rv=0;
  uint8_t firstRb=0,rbCount=0,gap=0,mcs=0;
  unsigned localized=0,distributed=0,compact=0;
  bool format1c=false,tdd=false;
  uint8_t mi=1;
  float cpScore=0, residualHz=0, adcDbfs=0;
  uint8_t packet[MaxTransportBits/8]={}, packetBytes=0;
  Result transport=Result::InvalidInput;
  Sib16Time time16;
  Sib8Time time8;
  UtcTime utc;
  Result issue = Result::Ok;
  uint16_t carrier100kHz = 0, tuningMHz = 0;
  uint16_t discoveredCells = 0, rejectedCells = 0;
  uint16_t pci = 65535, sfn = 0; // No synchronization hypothesis yet.
  uint32_t cellId = 0, captures = 0, mibs = 0;
  uint64_t rawTicks = 0;
  int64_t referenceUptimeUs = 0, utcAtReferenceUs = 0;
  double framePeriodUs = 0;
  float pssScore = 0, sssScore = 0;
  int timingSample = 0;
  uint8_t radioError = 0;
  uint8_t allocationFailure = 0;
  bool rawStable = true;
  float carrierCorrectionHz = 0;
  uint8_t timePayload[MaxTransportBits/8] = {};
  uint8_t timePayloadBytes = 0;
};
using ClockProgress = void (*)(ClockStatus, const ClockEvidence&);

// Allocate globally/static: owns approximately 133 KB of reusable DSP storage.
// Original dual-core ESP32, Arduino loop/core1, Wi-Fi and Bluetooth inactive.
// Optional serial frequency and PCI filters. No host time, saved frame counter, or saved UTC.
class Esp32LteClock {
 public:
  bool sync(uint32_t timeoutMs = 600000, const ClockConfig& config = ClockConfig(),
            ClockProgress progress = nullptr);
  void rewindScan(){ scanCursor_=hotCursor_=revisits_=0; revisit_=false; }
  ClockStatus status() const { return status_; }
  const ClockEvidence& evidence() const { return evidence_; }
 private:
  esp32_lte_raw::Receiver radio_;
  RfDecoder rf_;
  ClockConfig config_;
  ClockEvidence evidence_;
  ClockProgress progress_ = nullptr;
  ClockStatus status_ = ClockStatus::Idle;
  int64_t deadline_ = 0;
  int64_t cellDeadline_ = 0;
  uint32_t scanCursor_ = 0,hotCursor_=0; // Continues across timeout/retry on this instance.
  uint32_t revisits_=0;
  bool revisit_=false;
  uint16_t activeTuningMHz_ = 0;
  double activeCarrierHz_ = 0;
  bool timeScheduleFound_ = false;
  double phase_ = 0, period_ = 10000.2459, carrier_ = 0;
  uint16_t pci_ = 0, sfn_ = 0;
  bool stopped() const { return config_.cancel && *config_.cancel; }
  bool expired() const;
  void report(ClockStatus status);
  bool capture(const uint32_t*& words, uint64_t& stamp, uint64_t target = 0);
  bool scheduled(const uint32_t*& words, uint64_t& stamp, unsigned period,
                 unsigned remainder, unsigned subframe, unsigned& capturedSfn,bool syncCapture=false);
  bool acquire(const uint32_t* words, uint64_t stamp, Sync candidate);
  bool track();
  bool selectEdge(int side);
  Result receiveSi(const uint32_t* words,unsigned frame,unsigned sf,unsigned number);
  void readExtra(const SiSchedule&);
  bool readTimeBlock(const SiSchedule& schedule, unsigned source);
  bool receiveTime(const uint32_t* words, uint64_t stamp, Sync found);
};
} // namespace esp32_lte_time
