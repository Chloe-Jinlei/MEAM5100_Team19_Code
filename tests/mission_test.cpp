#include <cassert>
#include <cstring>
#include <cstdio>
#include <string>
#include <cstdint>
using String=std::string;
static uint32_t clockMs=100;
uint32_t millis(){return clockMs;}
struct { template<class... T> void printf(const char*,T...){} } Serial;
namespace GoalNav { struct Vec{float x=0,y=0;}; Vec mk(float x,float y){return {x,y};} enum class State{Idle,Done}; }
struct {GoalNav::State s=GoalNav::State::Idle;GoalNav::State state(){return s;}} gsCtl;
enum class HpMode{Idle,Done}; HpMode hpMode=HpMode::Idle;
enum {BEACON_NONE,BEACON_25HZ,BEACON_662HZ};
struct BeaconState{int freq=BEACON_NONE;bool dataValid=true,conflict=false;uint32_t updatedAt=100;};
struct ViveState{bool lok=true,rok=true;uint32_t updatedAt=100;float rx=110,ry=100,lx=90,ly=100;};
struct CubeFrame{bool ok=true;uint32_t at=100;};
struct CubeAutoConfig{int scanMode=0;};
BeaconState beacon; CubeAutoConfig cfg; bool low=false,high=false,grab=false,face=false,allowed=true;
int lowStarts=0,highStarts=0,returns=0,selected=99; bool withGrab=false;
const char *gsNote="low",*hpNote="high";char gsResult[80]="",hpResult[80]="";
bool motionAllowed(){return allowed;} bool goalScoreBusy(){return low;} bool highPatrolBusy(){return high;}
bool cubeAutoActive(){return grab;}bool beaconFaceActive(){return face;}
BeaconState readBeacon(){beacon.updatedAt=clockMs;return beacon;}
ViveState readVive(){ViveState v;v.updatedAt=clockMs;return v;}
CubeFrame readCubeFrame(){return {true,clockMs};}
CubeAutoConfig readCubeConfig(){return cfg;} void writeCubeConfig(CubeAutoConfig c){cfg=c;}
void beaconFaceStop(const char*){face=false;}const char* beaconFaceStart(bool){face=true;return nullptr;}
void highPatrolStop(const char*){high=false;}void goalScoreStop(const char*){low=false;}
void cubeAutoStop(const char*){grab=false;}
bool goalScoreStart(int gi,bool){selected=gi;low=true;lowStarts++;withGrab=false;return true;}
bool goalScoreChain(int gi,bool a){goalScoreStart(gi,a);withGrab=true;return true;}
bool highPatrolStart(bool g,bool){high=true;highStarts++;withGrab=g;return true;}
bool goalReturnStart(GoalNav::Vec r,GoalNav::Vec l,bool){assert(r.x==110&&l.x==90);returns++;low=true;return true;}
#define MISSION_HOST_TEST
#include "s3_integrated/score_mission.h"
void tick(){clockMs+=501;scoreMissionUpdate(true);}
void lowDone(){low=false;gsCtl.s=GoalNav::State::Done;strcpy(gsResult,"DONE");tick();}
int main(){
 beacon.freq=BEACON_25HZ;assert(scoreMissionStart(false,false));tick();assert(low&&selected==0&&!withGrab);lowDone();assert(missionCount==1&&!scoreMissionActive());
 beacon.freq=BEACON_NONE;assert(scoreMissionStart(false,true));assert(face);beacon.freq=BEACON_662HZ;tick();assert(!face&&missionHz==662);tick();assert(high&&withGrab);high=false;hpMode=HpMode::Done;strcpy(hpResult,"STOPPED");tick();assert(missionCount==0&&missionStep==MissionStep::Stopped);
 assert(scoreMissionStart(true,true));assert(cfg.scanMode==1);int before=lowStarts;
 for(int i=0;i<3;i++){tick();assert(withGrab&&selected==0);lowDone();assert(missionCount==i+1);if(i<2){tick();assert(missionStep==MissionStep::Return);lowDone();}}
 assert(missionStep==MissionStep::Done&&returns==2&&lowStarts-before==3&&cfg.scanMode==0);
 tick();assert(lowStarts-before==3);
 assert(scoreMissionStart(true,true));scoreMissionStop("STOP");tick();assert(!scoreMissionActive()&&!low&&!high&&cfg.scanMode==0);
 puts("PASS: 25 low, 662 high, grab/score, stop not success, 3 grabs + 2 returns, scan restore, no fourth grab");
}

