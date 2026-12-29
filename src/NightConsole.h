// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include <Arduino.h>
#include <esp_partition.h>
#include <stdarg.h>
#include <stdio.h>
#include "NightLog.h"

namespace night {
class Flash {
  const esp_partition_t* region=nullptr;
 public:
  size_t size(){
    region=esp_partition_find_first(ESP_PARTITION_TYPE_DATA,esp_partition_subtype_t(0x40),"nightlog");
    if(!region || region->address!=0x150000 || region->size!=0x2a0000){
      region=nullptr;return 0;
    }
    return region->size;
  }
  bool erase(size_t off){return esp_partition_erase_range(region,off,Sector)==ESP_OK;}
  bool read(size_t off,void* p,size_t n){return esp_partition_read(region,off,p,n)==ESP_OK;}
  bool write(size_t off,const void* p,size_t n){return esp_partition_write(region,off,p,n)==ESP_OK;}
};

class Console {
  Flash device;
  Journal<Flash> journal;
  char line[MaxLine],format[384];
  size_t len=0;
  unsigned errors=0;
  bool skip=false;
  void failed(){
    if(!errors++)Serial.println("[FLASH_FAIL] log incomplete; check 4MB partition layout");
  }
 public:
  Console():journal(device){}
  bool begin(){if(!journal.begin()){failed();return false;}return journal.sequence()!=0;}
  // These frames are sent directly, outside the logger and the radio task.
  // Never clear the journal on send: USB-UART cannot confirm receipt.
  void dump(){
    bool again;
    do{
      again=false;
      Serial.printf("\r\n[LOG_BEGIN] v=1 seq=%lu wrapped=%u errors=%u\r\n",
                    (unsigned long)journal.sequence(),unsigned(journal.wrapped()),errors);
      auto report=journal.dump([&](const char* p,size_t n){
        // A new reader can arrive halfway through unattended startup playback.
        // ENQ restarts at a clean frame boundary instead of losing the prefix.
        while(Serial.available() && Serial.peek()==5){Serial.read();again=true;}
        if(!again)Serial.write((const uint8_t*)p,n);
      });
      if(!again)Serial.printf("[LOG_END] bytes=%lu lines=%lu crc32=%08lX bad=%lu\r\n",
                    (unsigned long)report.bytes,(unsigned long)report.lines,
                    (unsigned long)report.crc,(unsigned long)report.bad);
    }while(again);
    Serial.flush();
  }
  void write(const uint8_t* data,size_t n){
    for(size_t i=0;i<n;++i){
      char ch=char(data[i]);
      if(ch=='\r')continue;
      if(len<MaxLine)line[len++]=ch;
      else skip=true;
      if(ch!='\n')continue;
      if(skip){failed();}
      else{
        if(!journal.append(line,len))failed();
        Serial.write((const uint8_t*)line,len-1);
        Serial.print("\r\n");
      }
      len=0;skip=false;
    }
  }
  void print(const char* s){write((const uint8_t*)s,strlen(s));}
  void println(const char* s=""){print(s);print("\n");}
  void printf(const char* fmt,...) __attribute__((format(printf,2,3))){
    va_list args;
    va_start(args,fmt);
    int n=vsnprintf(format,sizeof format,fmt,args);
    va_end(args);
    if(n<0||size_t(n)>=sizeof format){failed();return;}
    write((const uint8_t*)format,n);
  }
};
} // namespace night
