#pragma once
#include <Arduino.h>
#include "linkframe.h"

// UART2 RX16 <- S3 TX42; UART2 TX17 -> S3 RX39; common ground.
// AR,token starts a NEW session only while stopped. AX,token cancels.
// AC,token,seq,left+1000,right+1000 (counts/s, range -300..300).
// AK,token,seq,status,stopped,front,rf*10000+rm: status 1 active, 2 fault, 3 cancelled (ToF: 0 unknown, 9999 no echo).
// Every AC command expires in 250ms; SP permission expires in 300ms.
struct CubeRemoteState {
  uint32_t token=0, commandAt=0, spAt=0;
  uint16_t seq=0, spSeq=0;
  uint8_t status=0;
  bool enabled=false;
  int16_t left=0, right=0;
};
static portMUX_TYPE remoteMux=portMUX_INITIALIZER_UNLOCKED;
static CubeRemoteState remote;
static bool remoteMayArm=false, remoteStopped=false;
static volatile uint16_t remoteFrontMm=0; // 0=invalid/stale, 9999=noEcho(clear), 1..2000=front ToF mm
static volatile uint16_t remoteRfMm=0, remoteRmMm=0; // [AVOID 12-08] right-front / right-middle ToF, same coding
static CubeRemoteState remoteRead() {
  portENTER_CRITICAL(&remoteMux);
  CubeRemoteState copy=remote;
  portEXIT_CRITICAL(&remoteMux);
  return copy;
}
static void remoteCancel(uint8_t status=3) {
  portENTER_CRITICAL(&remoteMux);
  if (remote.status==1) { remote.status=status; remote.left=remote.right=0; }
  portEXIT_CRITICAL(&remoteMux);
}
static bool remoteForwardSeq(uint16_t incoming,uint16_t previous) {
  return incoming && (!previous || (uint16_t)(incoming-previous)<32768U) && incoming!=previous;
}
static CubeRemoteState remoteChecked(uint32_t now) {
  portENTER_CRITICAL(&remoteMux);
  if (remote.status==1 && (!remote.enabled || now-remote.spAt>=300 || now-remote.commandAt>=250)) {
    remote.status=2; remote.left=remote.right=0;
  }
  CubeRemoteState copy=remote;
  portEXIT_CRITICAL(&remoteMux);
  return copy;
}
static void remoteSend(const char *tag,const uint32_t *values,int count) {
  char out[LINK_MAX_LINE+2];
  size_t n=LinkFrame::build(out,sizeof(out),tag,values,count);
  if(n) Serial2.write((const uint8_t*)out,n);
}
// Called by the existing S3Link reader; there must be only ONE UART reader.
static bool remoteHandleLine(const char *line,size_t length) {
    char tag[3]; uint32_t v[LINK_MAX_FIELDS];
    int n=LinkFrame::parse(line,length,tag,v,LINK_MAX_FIELDS);
    if(n<0) return false;
    bool handled=false;
    const uint32_t now=millis();
    portENTER_CRITICAL(&remoteMux);
    // A late packet cannot renew an already expired session.
    if(remote.status==1 && (!remote.enabled || now-remote.spAt>=300 || now-remote.commandAt>=250)) {
      remote.status=2;remote.left=remote.right=0;
    }
    if(n==3 && strcmp(tag,"SP")==0 && v[0]>0 && v[0]<=65535 && v[1]<=100 && v[2]<=1) {
      // SP sequence can reset when S3 reboots; an expired lease already faults auto.
      if(v[0]!=remote.spSeq || now-remote.spAt>=300) {
        remote.spSeq=v[0]; remote.spAt=now; remote.enabled=v[1]>0 && v[2]==1;
        if(!remote.enabled && remote.status==1) {remote.status=2;remote.left=remote.right=0;}
      }
      // Let existing S3Link also process SP for ordinary/manual operation.
    } else if(n==1 && strcmp(tag,"AR")==0 && v[0]!=0 && v[0]!=remote.token) {
      handled=true;
      remote.token=v[0];remote.seq=0;remote.left=remote.right=0;
      remote.status=(remoteMayArm && remoteStopped && remote.enabled && now-remote.spAt<300)?1:2;
      remote.commandAt=now;
    } else if(n==1 && strcmp(tag,"AX")==0 && v[0]==remote.token) {
      handled=true;
      remote.status=3;remote.left=remote.right=0;
    } else if(n==4 && strcmp(tag,"AC")==0 && v[0]==remote.token && remote.status==1 &&
              v[1]<=65535 && remoteForwardSeq(v[1],remote.seq) &&
              v[2]>=300 && v[2]<=1700 && v[3]>=300 && v[3]<=1700) {
      handled=true;
      remote.seq=v[1];remote.commandAt=now;
      remote.left=(int)v[2]-1000;remote.right=(int)v[3]-1000;
    }
    portEXIT_CRITICAL(&remoteMux);
    return handled;
}
static void remoteReply() {
  static uint32_t last=0;
  if(millis()-last<50) return;
  last=millis();
  CubeRemoteState s=remoteChecked(last);
  // [AVOID 12-08] 6th field = rightFront*10000 + rightMid, so the S3 can follow obstacles on the right
  uint32_t ak[]={s.token,s.seq,s.status,(uint32_t)remoteStopped,(uint32_t)remoteFrontMm,
                 (uint32_t)remoteRfMm*10000UL+(uint32_t)remoteRmMm};
  remoteSend("AK",ak,6);
}
