#include <cassert>
#include <cstdio>
#include <cstring>
#include <initializer_list>
#include "s3_integrated/goal_nav_core.h"
using namespace GoalNav;
Input pose(Vec C,float heading,uint32_t now,const Config& c){
 Input in;in.now=now;in.viveNew=in.viveOk=in.leftOk=true;
 float k=norm(sub(LowStraight::releaseR(),LowStraight::releaseL()))/185;
 Vec d=mul(unit(heading-PI_F/2-c.dualOffsetDeg*D2R),185*k/2);
 in.sx=C.x+d.x;in.sy=C.y+d.y;in.lx=C.x-d.x;in.ly=C.y-d.y;return in;
}
int main(){
 Config cfg;cfg.runTimeoutMs=90000;
 cfg.goals[0].e1=mk(1600,3800);cfg.goals[0].e2=mk(1600,4050);
 cfg.goals[1].e1=mk(6000,3800);cfg.goals[1].e2=mk(6000,4050);
 LowStraight c;c.begin(cfg,100);
 assert(fabs(c.finalHeading*R2D-(-179.3f))<0.2);
 auto mid=mul(add(c.gateA(),c.gateB()),0.5f);
 // Arrival is permanent even when the midpoint shifts during final rotation.
 c.phase=LowStraight::Phase::TravelDrive;
 Vec C=add(c.finalAxle,mul(unit(0),115*c.scale));
 c.tick(pose(C,0,140,cfg));assert(c.phase==LowStraight::Phase::FinalTurn);
 c.tick(pose(add(c.finalAxle,mul(unit(1),115*c.scale)),1,160,cfg));assert(c.phase==LowStraight::Phase::FinalTurn);
 // Full differential-drive simulation from the opposite half, for several lateral start positions.
 for(float y:{3400.f,4198.f,4500.f}){
   c.begin(cfg,100);float h=PI_F;Vec axle=sub(mk(5000,y),mul(unit(h),115*c.scale));bool jaw=false;int opens=0;bool visited[3]={false,false,false};
   for(uint32_t t=120;t<90000;t+=20){
     C=add(axle,mul(unit(h),115*c.scale));Input in=pose(C,h,t,cfg);in.jawOpenDone=jaw;
     Output o=c.tick(in);if(c.phase==LowStraight::Phase::Waypoints && c.waypoint.state()==ViveNav::State::Arrived) visited[c.waypoint.index()]=true;if(o.grip==Grip::OpenJaw){opens++;jaw=true;}
     float v=(o.left+o.right)*.5f*cfg.mmPerCount;float w=(o.right-o.left)*cfg.mmPerCount/cfg.trackMm;
     h=wrapRad(h+w*.02f);axle=add(axle,mul(unit(h),v*.02f*c.scale));
     if(c.phase==LowStraight::Phase::Done)break;
   }
   if(c.phase!=LowStraight::Phase::Done)printf("FAIL y=%.0f phase=%d note=%s dist=%.1f err=%.1f\n",y,int(c.phase),c.note,c.dist,c.err*R2D);
   assert(c.phase==LowStraight::Phase::Done);assert(opens==1);assert(visited[0]&&visited[1]&&visited[2]);
   assert(fabs(axle.x-c.finalAxle.x)/c.scale<=101 && fabs(axle.y-c.finalAxle.y)/c.scale<=101);assert(fabs(wrapRad(h-c.finalHeading))*R2D<=15.1f);
 }
 puts("PASS: both waypoints then adjustment point in order, image-4 heading, arrival latch, 3 full simulations, one release");
 // Offsets inside the expanded box release once; outside either axis must not release.
 for(Vec offset : {mk(95,95),mk(-95,-95),mk(105,0),mk(0,105)}) {
   c.begin(cfg,100);c.phase=LowStraight::Phase::TravelDrive;
   Vec actual=add(c.finalAxle,mul(offset,c.scale));
   Vec centre=add(actual,mul(unit(c.finalHeading),115*c.scale));
   c.tick(pose(centre,c.finalHeading,120,cfg));
   Output o=c.tick(pose(centre,c.finalHeading,140,cfg));
   bool inside=fabs(offset.x)<100 && fabs(offset.y)<100;
   assert((o.grip==Grip::OpenJaw)==inside);
   assert(c.tick(pose(centre,c.finalHeading,160,cfg)).grip==Grip::None);
 }
 puts("PASS: 95 mm diagonal releases, 105 mm on either axis does not, no repeated jaw command");
 Controller wrapper;assert(wrapper.startStraightA(cfg,100));
 wrapper.tick(pose(mid,PI_F,120,cfg));assert(strstr(wrapper.note(),"Waypoint 1"));
 wrapper.stop();assert(!wrapper.active());assert(wrapper.start(cfg,1,140));
 assert(strcmp(wrapper.note(),"White line reached: turn toward release position")!=0);
 puts("PASS: production controller integration, stop, ordinary B mode reset");
 Input home=pose(mk(5000,3400),PI_F,100,cfg);
 c.beginReturn(cfg,mk(home.sx,home.sy),mk(home.lx,home.ly),100);
 float h=-175.2f*D2R;Vec axle=sub(LowStraight::releaseC(),mul(unit(h),115*c.scale));
 for(uint32_t t=120;t<90000;t+=20){
   Input in=pose(add(axle,mul(unit(h),115*c.scale)),h,t,cfg);
   Output o=c.tick(in);assert(o.grip==Grip::None);
   float v=(o.left+o.right)*.5f*cfg.mmPerCount,w=(o.right-o.left)*cfg.mmPerCount/cfg.trackMm;
   h=wrapRad(h+w*.02f);axle=add(axle,mul(unit(h),v*.02f*c.scale));
   if(c.phase==LowStraight::Phase::Done)break;
 }
 assert(c.phase==LowStraight::Phase::Done);assert(fabs(wrapRad(h-PI_F))*R2D<=15.1f);
 assert(norm(sub(axle,c.finalAxle))/c.scale<=61);
 puts("PASS: direct return from release, original heading restored, no jaw commands on return");
}
