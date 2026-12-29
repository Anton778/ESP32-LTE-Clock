// SPDX-License-Identifier: GPL-3.0-only
// 2026-12-30. Standalone passive LTE clock for the original ESP32.
#include <Arduino.h>
#include "Esp32LteClock.h"
#include "NightConsole.h"
#include <esp_timer.h>
#include <esp_system.h>
#include <sys/time.h>
#include <time.h>
#include <cstring>

using namespace esp32_lte_time;
namespace {
constexpr int LOCAL_HOURS = 7; // Novosibirsk, a display setting only.
constexpr int64_t SECOND = 1000000LL;
static Esp32LteClock receiver;
static night::Console logPort;
static bool exportPending=false;
static bool restartScan=false, haveTime=false;
static uint16_t pinned=0, wantedPci=65535, lastCarrier=0;
static unsigned lastSource=0;
static int64_t nextSearch=0, lastSync=0;
static time_t lastPrinted=0;
static unsigned visits=0, mibCount=0, schedules=0, advertised=0;
static ClockStatus previous=ClockStatus::Idle;

static bool verbose=true, hot=false, deep=false, extra=false;
static bool rewindNext=false;
// 2026-12-28. ASCII avoids split UTF-8 characters in some USB terminals.
static bool russian=false;
static EdgeMode edgeMode=EdgeMode::Auto;
const char* lang(const char* plain,const char* ru){return russian?ru:plain;}
const char* edgeName(){
  return edgeMode==EdgeMode::Low?"LOW":edgeMode==EdgeMode::High?"HIGH":
    edgeMode==EdgeMode::Center?"CENTER":"AUTO";
}
const char* modeName(){return pinned?"F":hot?"HOT":deep?"DEEP":"AUTO";}
const char* yn(bool y){return y?"YES":"NO";}
const char* network(const NetworkId& n) {
  if(n.mcc==250&&n.digits==2){
    switch(n.mnc){
      case 1:return "MTS";
      case 2:return "MegaFon";
      case 11:return "Yota";
      case 20:return "t2";
      case 99:return "Beeline";
    }
  }
  return "?";
}
struct Seen {
  uint16_t carrier=0,pci=0,tac=0;
  uint8_t rb=0,ports=0,band=0;
  NetworkId plmn;
  uint32_t eci=0;
  bool sib1=false,s8=false,s16=false,synced=false;
};
static Seen history[48];
static unsigned head=0;
void remember(ClockStatus s,const ClockEvidence& e) {
  Seen* item=nullptr;
  for(auto& row:history)
    if(row.carrier==e.carrier100kHz&&row.pci==e.pci){item=&row;break;}
  if(!item){item=&history[head];head=(head+1)%48;*item={};}
  if(s==ClockStatus::ScheduleRead&&item->sib1&&item->eci!=e.cellId)*item={};
  auto& r=*item;
  r.carrier=e.carrier100kHz;r.pci=e.pci;r.rb=e.profile.resourceBlocks;r.ports=e.profile.ports;
  if(s==ClockStatus::ScheduleRead){
    r.sib1=true;r.plmn=e.schedule.networks[0];r.tac=e.schedule.tac;r.eci=e.cellId;
    r.band=e.band;r.s8=e.hasSib8;r.s16=e.hasSib16;
  }
  if(s==ClockStatus::Synced)r.synced=true;
}
void listCells(){
  unsigned n=0,s=0,adv=0;
  for(auto& r:history)if(r.carrier){
    ++n;
    logPort.printf("[CELL] %u kHz PCI=%u RB=%u ports=%u ",unsigned(r.carrier)*100,r.pci,r.rb,r.ports);
    if(!r.sib1){logPort.println("SIB1=?");continue;}
    ++s;if(r.s8||r.s16)++adv;
    logPort.printf("B%u %03u-%0*u %s TAC=%u ECI=%lu SIB8=%s SIB16=%s sync_seen=%s\n",
      r.band,r.plmn.mcc,int(r.plmn.digits),r.plmn.mnc,network(r.plmn),r.tac,
      (unsigned long)r.eci,yn(r.s8),yn(r.s16),yn(r.synced));
  }
  logPort.printf("[LIST] %s cells=%u SIB1=%u SIB8/16=%u UTC=%s ALL=%s\n",modeName(),n,s,adv,yn(haveTime),yn(extra));
}
void printSchedule(const ClockEvidence& e){
  const auto& d=e.schedule;
  if(e.tdd)logPort.printf("[TDD] B38 config=%u special=%u mi=%u\n",
       unsigned(d.tddConfig),unsigned(d.specialPattern),unsigned(e.mi));
  for(unsigned i=0;i<d.plmns;++i){
    const auto& net=d.networks[i];
    logPort.printf("[PLMN] %03u-%0*u %s reserved=%s\n",net.mcc,int(net.digits),net.mnc,
                  network(net),yn(net.reserved));
  }
  int channel=earfcn(d.band,e.carrier100kHz);
  logPort.printf("[ID] B%u ",d.band);
  if(channel>=0)logPort.printf("EARFCN=%d ",channel);
  logPort.printf("TAC=%u ECI=%lu macro_eNB=%lu localCell=%u\n",d.tac,
    (unsigned long)d.cellId,(unsigned long)(d.cellId>>8),unsigned(d.cellId&255));
  if(!verbose)return;
  logPort.printf("[ACCESS] barred=%s intraFreqAllowed=%s CSG=%s Qrxlevmin=%d dBm offset=%d dB",
     yn(d.barred),yn(d.reselect),yn(d.csgMemberOnly),int(d.minRxDbm),int(d.rxOffsetDb));
  if(d.hasCsg)logPort.printf(" csgId=%lu",(unsigned long)d.csgId);
  if(d.hasPmax)logPort.printf(" Pmax=%d dBm",int(d.pmax));
  logPort.printf(" tag=%u ext=%s\n",d.tag,yn(d.extensions));
  for(unsigned i=0;i<d.entries;++i){
    logPort.printf("[MAP] SI=%u period=%u ms start=%u ms window=%u ms",i+1,10*d.periods[i],i*d.windowMs,d.windowMs);
    if(!i)logPort.print(" SIB2");
    for(unsigned j=d.bounds[i];j<d.bounds[i+1];++j){
      unsigned id=d.types[j];
      if(id<=18)logPort.printf(" SIB%u",id+3);
      else if(id==22)logPort.print(" SIB26a");
      else if(id<=25)logPort.printf(" SIB%u",id+(id<22?5:4));
      else logPort.printf(" ext-index=%u",id-16);
    }
    logPort.println();
  }
}
void displayBlock(const ClockEvidence& e){
  if(verbose){
    logPort.printf("[PHY] SI=%u SFN=%u sf=%u LO=%u MHz ADC=%.1f dBFS CFO=%.0f Hz fine=%.0f Hz CP=%.3f start=%d bins=%u/%u\n",
        e.siNumber,e.siFrame,e.subframe,e.tuningMHz,e.adcDbfs,e.carrierCorrectionHz,e.residualHz,e.cpScore,e.timingSample,e.gridBins,12*e.profile.resourceBlocks);
    if(e.tdd)logPort.printf("[TDD_PHY] mi=%u\n",unsigned(e.mi));
    logPort.printf("[DCI] 1A_local=%u 1A_dist=%u 1C=%u",e.localized,e.distributed,e.compact);
    if(e.controlSymbols)logPort.printf(" last=%s symbols=%u AL=%u firstVRB=%u length=%u gap=%u index=%u RV=%u",
       e.format1c?"1C":"1A",e.controlSymbols,e.aggregation,e.firstRb,e.rbCount,e.gap,e.mcs,e.rv);
    logPort.printf(" TBS=%u result=%s\n",e.assignedBits,resultName(e.transport));
    if(e.assignedBins)logPort.printf("[PDSCH] PCI=%u PRB=%u..%u bins=%u/%u\n",
       e.pci,e.firstRb,e.firstRb+e.rbCount-1,e.coveredBins,e.assignedBins);
  }
  if(e.packetBytes&&(verbose||extra)){
    const char* digits="0123456789ABCDEF";
    // Emit one complete line without dynamic allocation for each byte.
    char row[80+2*sizeof(e.packet)];
    const int prefix=snprintf(row,sizeof(row),"[BCCH] kHz=%u PCI=%u SFN=%u sf=%u SI=%u HEX=",
       100u*e.carrier100kHz,e.pci,e.siFrame,e.subframe,e.siNumber);
    if(prefix<=0||e.packetBytes>sizeof(e.packet)||size_t(prefix)+2*e.packetBytes+2>sizeof(row))return;
    size_t n=size_t(prefix);
    for(unsigned j=0;j<e.packetBytes;++j){
      row[n++]=digits[e.packet[j]>>4];row[n++]=digits[e.packet[j]&15];
    }
    row[n++]='\r';row[n++]='\n';
    logPort.write(reinterpret_cast<const uint8_t*>(row),n);
  }
}
void help(){
  logPort.println("B38 TDD first | Flash log enabled by partitions.csv | READLOG replay");
  logPort.printf("EDGE AUTO / CENTER / LOW / HIGH (20 MHz, now %s) | ASCII / RU\n",edgeName());
  logPort.println(lang("AUTO quick scan | HOT 18 channels | DEEP more retries | FIRST restart","AUTO быстрый обход | HOT 18 частот | DEEP полный | FIRST с начала"));
  logPort.println(lang("F 1872500 180 or F 1872500 (kHz, PCI) | LIST cells","F 1872500 180 или F 1872500 (кГц, PCI) | LIST список сот"));
  logPort.println(lang("ALL ON / ALL OFF extra SI | QUIET / VERBOSE | HELP","ALL ON / ALL OFF другие окна SI | QUIET / VERBOSE | HELP"));
}

void printTime() {
  if(!haveTime)return;
  timeval tv;
  if(gettimeofday(&tv,nullptr)!=0 || tv.tv_sec==lastPrinted)return;
  lastPrinted=tv.tv_sec;
  time_t localSec=tv.tv_sec+LOCAL_HOURS*3600;
  tm z={}, local={};
  if(!gmtime_r(&tv.tv_sec,&z)||!gmtime_r(&localSec,&local))return;
  unsigned age=unsigned((esp_timer_get_time()-lastSync)/SECOND);
  // The continuous one-second display is not a new RF observation.
  // Keep the first time and one heartbeat per minute in the journal.
  static int64_t recorded=-60000000;
  char stamp[128];
  snprintf(stamp,sizeof stamp,"UTC %04d-%02d-%02d %02d:%02d:%02d   UTC%+d %04d-%02d-%02d %02d:%02d:%02d   SIB%u age=%us\n",
    z.tm_year+1900,z.tm_mon+1,z.tm_mday,z.tm_hour,z.tm_min,z.tm_sec,
    LOCAL_HOURS,local.tm_year+1900,local.tm_mon+1,local.tm_mday,local.tm_hour,local.tm_min,local.tm_sec,
    lastSource,age);
  if(lastSync>recorded||esp_timer_get_time()-recorded>=60*SECOND){
    logPort.print(stamp); recorded=esp_timer_get_time();
  }else Serial.print(stamp);
}

// The serial console can select a radio frequency. It has no clock-setting command.
void commands() {
  static char line[24]; static unsigned n=0;static bool overflow=false;
  for(unsigned k=0;k<64&&Serial.available();++k) {
    int c=Serial.read();
    if(c==5){ // Web Serial ENQ. No clock or host timestamp can be supplied.
      n=0;overflow=false;exportPending=true;restartScan=true;return;
    }
    if(c=='\r'||c=='\n') {
      if(!n&&!overflow)continue;
      line[n]=0; n=0;
      if(overflow){overflow=false;help();continue;}
      // Defer reading flash until sync() has released the I/Q buffer.
      if(!strcmp(line,"READLOG")){exportPending=true;restartScan=true;return;}
      if(!strcmp(line,"HELP")){help();continue;}
      if(!strcmp(line,"LIST")){listCells();continue;}
      if(!strcmp(line,"QUIET")||!strcmp(line,"VERBOSE")){
        verbose=line[0]=='V';logPort.println(line);continue;
      }
      if(!strcmp(line,"ASCII")||!strcmp(line,"RU")){
        russian=!strcmp(line,"RU");logPort.println(line);continue;
      }
      if(!strncmp(line,"EDGE ",5)){
        if(!strcmp(line+5,"AUTO"))edgeMode=EdgeMode::Auto;
        else if(!strcmp(line+5,"CENTER"))edgeMode=EdgeMode::Center;
        else if(!strcmp(line+5,"LOW"))edgeMode=EdgeMode::Low;
        else if(!strcmp(line+5,"HIGH"))edgeMode=EdgeMode::High;
        else{help();continue;}
        logPort.printf("[EDGE_MODE] %s\n",edgeName());
      }else if(!strcmp(line,"ALL ON")||!strcmp(line,"ALL OFF"))extra=!strcmp(line,"ALL ON");
      else if(!strcmp(line,"HOT")||!strcmp(line,"DEEP")||!strcmp(line,"FIRST")){
        hot=!strcmp(line,"HOT");deep=!strcmp(line,"DEEP");pinned=0;wantedPci=65535;
        if(!hot&&!deep)rewindNext=true;
      }else if(parseScanCommand(line,pinned,wantedPci)){
        hot=deep=false;
      }else{help();continue;}
      restartScan=true;nextSearch=0;lastCarrier=0;
      logPort.printf("[%s] ALL=%s",pinned?"FREQ":modeName(),yn(extra));
      if(pinned)logPort.printf(" %u kHz",unsigned(pinned)*100);
      if(wantedPci!=65535)logPort.printf(" PCI=%u",wantedPci);
      logPort.println();
    } else if(n<sizeof(line)-1)line[n++]=char(c);
    else overflow=true;
  }
}
void progress(ClockStatus s, const ClockEvidence& e) {
  commands();
  if(restartScan)return;
  if(s!=ClockStatus::Synced)printTime();
  bool changed=previous!=s;
  previous=s;
  unsigned f=unsigned(e.carrier100kHz)*100;
  if(s==ClockStatus::MibRead||s==ClockStatus::ScheduleRead||s==ClockStatus::Synced)remember(s,e);
  switch(s) {
    case ClockStatus::Searching:
      if(visits!=e.scanVisits) {
        visits=e.scanVisits;
        logPort.printf("[SCAN] %u kHz  t=%us %s LO=%u MHz %s\n",f,unsigned(millis()/1000),
                       modeName(),e.tuningMHz,e.tdd?"TDD B38":"FDD");
      }
      break;
    case ClockStatus::Acquiring:
      if(verbose&&changed&&!e.mibHits)logPort.printf("[PSS/SSS] %u kHz  PCI_candidate=%u  PSS=%.2f SSS=%.2f\n",f,unsigned(e.pci),e.pssScore,e.sssScore);
      break;
    case ClockStatus::MibRead: {
      ++mibCount;
      const Mib& m=e.profile;
      const char* ng=m.phichResource==2.f?"2":(m.phichResource==1.f?"1":(m.phichResource==.5f?"1/2":"1/6"));
      logPort.printf("[MIB] %u kHz  PCI=%u  RB=%u  ports=%u  PHICH=%s  Ng=%s  SFN=%u\n",
        f,unsigned(e.pci),unsigned(m.resourceBlocks),unsigned(m.ports),m.extendedPhich?"extended":"normal",ng,unsigned(m.sfn));
      auto w=bandwidth(m.resourceBlocks);
      logPort.printf("[BW] %u.%u MHz%s\n",w.tenthsMHz/10,w.tenthsMHz%10,m.resourceBlocks==100?" partial / edge erasures":"");
      if(verbose)logPort.printf("[PBCH] HEX=%06lX ADC=%.1f dBFS CFO=%.1f Hz\n",(unsigned long)m.raw24,e.adcDbfs,e.carrierCorrectionHz);
      break;
    }
    case ClockStatus::MibNotConfirmed:
      if(verbose)logPort.printf("[MIB_FAIL] PCI=%u  MIB=%u  %s\n",unsigned(e.pci),unsigned(e.mibHits),
        e.mibHits?lang("frame lock not confirmed","Синхронизация по кадрам не подтверждена"):lang("no valid MIB","MIB не прочитан"));
      break;
    case ClockStatus::FrameLocked:
      logPort.printf("[LOCK] PCI=%u  SFN=%u  T=%.4f us  delta=%+.2f ppm\n",unsigned(e.pci),unsigned(e.sfn),e.framePeriodUs,(e.framePeriodUs-10000.)*100.);
      break;
    case ClockStatus::UnsupportedCell: logPort.println(lang("[SKIP] unsupported cell profile","[SKIP] Профиль соты не поддерживается")); break;
    case ClockStatus::ExtraSi:
      logPort.printf("[EXTRA] SI=%u\n",e.siNumber);
      break;
    case ClockStatus::Passband:
      logPort.printf("[EDGE] PCI=%u %s LO=%u MHz carrier=%u kHz\n",
         e.pci,e.edgeSide<0?"LOW":"HIGH",e.tuningMHz,f);
      break;
    case ClockStatus::Transport:
      displayBlock(e);
      break;
    case ClockStatus::ReadingSchedule:
      if(verbose)logPort.printf(lang("[SI] SIB1 attempt=%u\n","[SI] Чтение SIB1, попытка %u\n"),e.sib1Captures+1);
      break;
    case ClockStatus::ScheduleRead:
      ++schedules; if(e.hasSib8||e.hasSib16)++advertised;
      logPort.printf("[SIB1] B%u  PCI=%u  SIB8=%s  SIB16=%s\n",unsigned(e.band),unsigned(e.pci),
        e.hasSib8?"YES":"NO",e.hasSib16?"YES":"NO");
      printSchedule(e);
      break;
    case ClockStatus::NoBroadcast: logPort.println(lang("[NO_SIB] SIB8 and SIB16 absent from schedule","[NO_SIB] В расписании нет SIB8 и SIB16"));break;
    case ClockStatus::SiNotRead:
      logPort.printf("[SI_FAIL] PCI=%u  IQ=%u  DCI=%u  supported=%u  CRC_OK=%u\n",
        unsigned(e.pci), unsigned(e.sib1Captures),unsigned(e.sib1Dci),unsigned(e.sib1Supported),unsigned(e.sib1Crc));
      if(e.sib1Crc)logPort.printf("[SIB1_PARSE] %s\n",resultName(e.issue));
      break;
    case ClockStatus::ReadingTime:
      if(verbose)logPort.printf("[READ] SIB%u\n",unsigned(e.source));
      break;
    case ClockStatus::NoField: logPort.printf(lang("[NO_TIME] SIB%u time field absent\n","[NO_TIME] SIB%u без поля времени\n"),unsigned(e.source));break;
    case ClockStatus::TimeNotRead: logPort.printf("[TIME_FAIL] SIB%u  %s\n",unsigned(e.source),resultName(e.issue));break;
    case ClockStatus::ConversionError: logPort.printf("[UTC_FAIL] SIB%u  %s\n",unsigned(e.source),resultName(e.issue));break;
    case ClockStatus::Synced:
      lastSync=esp_timer_get_time();lastCarrier=e.carrier100kHz;lastSource=e.source;
      lastPrinted=0;haveTime=true;
      logPort.printf("[SYNC_OK] LTE SIB%u  %u kHz  PCI=%u  t=%us\n",lastSource,f,unsigned(e.pci),unsigned(millis()/1000));
      if(verbose){
        logPort.printf("[TIME] ticks=%llu GPS-UTC=%d s step=%lu ns ref=%lld us\n",
          (unsigned long long)e.rawTicks,int(e.utc.gpsMinusUtc),(unsigned long)e.utc.resolutionNs,(long long)e.referenceUptimeUs);
        if(e.source==16){
          if(e.time16.hasZone)logPort.printf("[ZONE] offset=%d min\n",15*int(e.time16.zoneQuarterHours));
          if(e.time16.hasDst)logPort.printf("[DST] code=%u\n",e.time16.dst);
          if(e.time16.hasLeap)logPort.printf("[LEAP] GPS-UTC=%d s\n",int(e.time16.gpsMinusUtc));
        }else logPort.printf("[CDMA] bits=%u synchronized=%s\n",e.time8.width,yn(e.time8.eutraSynchronized));
      }
      printTime();
      break;
    case ClockStatus::TimedOut:
      logPort.printf(lang("[RETRY] visits=%u MIB=%u SIB1=%u SIB8/16=%u capture_failures=%u/%u\n","[RETRY] Проверок частот=%u MIB=%u SIB1=%u с SIB8/16=%u ошибок захвата=%u/%u\n"),
        visits,mibCount,schedules,advertised,unsigned(e.failedCaptures),unsigned(e.captures));
      break;
    case ClockStatus::NoMemory: logPort.printf(lang("[RAM_FAIL] stage=%u free=%u bytes\n","[RAM_FAIL] Этап %u, свободно %u байт\n"),unsigned(e.allocationFailure),unsigned(ESP.getFreeHeap()));break;
    case ClockStatus::RadioError: logPort.printf("[RADIO_FAIL] %u  %s\n",unsigned(e.radioError),
        e.radioError?esp32_lte_raw::Receiver::errorMessage(esp32_lte_raw::Error(e.radioError)):"config");break;
    default:break;
  }
}
} // namespace

void setup() {
  Serial.begin(115200);
  delay(800);
  const bool historyFound=logPort.begin();
  if(historyFound){
    // WROOM has no native USB. A terminal may reset EN on open, or not.
    // Wait for USB enumeration, or let the offline reader request it early.
    Serial.println("[LOG_READY] previous records; automatic replay in 12 s");
    const unsigned start=millis();
    while(millis()-start<12000&&!exportPending&&!restartScan){commands();delay(15);}
    if(!restartScan||exportPending)logPort.dump();
    exportPending=false;
  }
  logPort.printf("[BOOT] LTE Clock 1.2.0 ESP32 115200 8N1 reset=%d\n",int(esp_reset_reason()));
  logPort.println(lang("Looking for UTC over LTE. Wait for SYNC_OK.","Ищу UTC по LTE. Время появится после SYNC_OK."));
  help();
}

void loop() {
  commands();
  if(exportPending){
    exportPending=false;
    logPort.dump();
    restartScan=false;
  }
  printTime();
  if(esp_timer_get_time()<nextSearch) {delay(35);return;}
  restartScan=false;
  visits=mibCount=schedules=advertised=0;
  previous=ClockStatus::Idle;
  ClockConfig cfg;
  if(rewindNext){receiver.rewindScan();rewindNext=false;}
  cfg.regionalFirst=true;
  cfg.hotOnly=hot;cfg.extraSi=extra;cfg.edgeMode=edgeMode;
  cfg.poll=commands;
  if(!pinned&&!deep&&!lastCarrier){
    cfg.cellAttempts=1;
    cfg.capturesPerFrequency=hot?20:14;
    cfg.scheduleAttempts=hot?4:3;
  }
  cfg.cancel=&restartScan;
  bool reacquire=haveTime&&lastCarrier&&!pinned;
  cfg.only100kHz=pinned?pinned:lastCarrier;
  cfg.onlyPci=wantedPci;
  bool ok=receiver.sync(reacquire?180000U:600000U,cfg,progress);
  if(restartScan){nextSearch=0;return;}
  if(ok)nextSearch=esp_timer_get_time()+3600*SECOND;
  else {
    if(reacquire)lastCarrier=0;
    if(haveTime)logPort.println(lang("[HOLDOVER] Local oscillator. Continuing scan.","[HOLDOVER] Часы идут от генератора платы. Продолжаю поиск."));
    nextSearch=esp_timer_get_time()+5*SECOND;
  }
}
