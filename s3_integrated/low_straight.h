#pragma once
// Included inside GoalNav after Config/Input/Output. Raw Vive coordinates, no old field homography.
class LowStraight {
public:
    enum class Phase { TravelTurn, TravelDrive, FinalTurn, Release, Done, Fault, Waypoints };
    static Vec gateA() { return mk(1731.0f, 3636.5f); } // image 1: delayed reading retained by request
    static Vec gateB() { return mk(1852.0f, 3198.0f); } // image 2
    static Vec releaseL() { return mk(1834, 3501); }
    static Vec releaseR() { return mk(1815, 3788); }
    static Vec releaseC() { return mul(add(releaseL(), releaseR()), 0.5f); }
    static Vec closest(Vec p) {
        Vec d=sub(gateB(),gateA());
        float t=clampf(dot(sub(p,gateA()),d)/dot(d,d),0,1);
        return add(gateA(),mul(d,t));
    }
    void begin(const Config& cfg, uint32_t now) {
        c=cfg;
        // Matches the supplied Vive-page headings (178.9 / -177.5 deg), not old low-goal teach offsets.
        const ViveNav::Calib cal;
        c.dualOffsetDeg=cal.headingOffsetDeg;c.turnSign=cal.turnSign;c.swapLR=cal.swapLR;
        scale=norm(sub(releaseR(),releaseL()))/185.0f;
        finalHeading=heading(releaseR(),releaseL());
        finalAxle=sub(releaseC(),mul(unit(finalHeading),115.0f*scale));
        returnOnly=false; phase=Phase::Waypoints; since=started=now; lastPose=0;
        gateTarget=closest(mk(3011,4150));
        ViveNav::Config navCfg;
        navCfg.targets[0]={4978,4198}; navCfg.targets[1]={3011,4150};
        navCfg.targets[2]={gateTarget.x,gateTarget.y};
        navCfg.count=3; navCfg.arriveRadius=60.0f*scale;
        navCfg.runTimeoutMs=cfg.runTimeoutMs;
        waypoint.start(navCfg,cal,now);navSample=ViveNav::Sample();
        note="Waypoint 1: (4978,4198)";
    }
    void beginReturn(const Config& cfg, Vec R, Vec L, uint32_t now) {
        begin(cfg,now);returnOnly=true;
        scale=norm(sub(R,L))/185.0f;finalHeading=heading(R,L);
        finalAxle=sub(mul(add(R,L),0.5f),mul(unit(finalHeading),115.0f*scale));
        next(Phase::TravelTurn,"Return: turn toward start",now);
    }
    float heading(Vec R, Vec L) const {
        Vec d=c.swapLR?sub(L,R):sub(R,L);
        return wrapRad(ang(d)+PI_F/2+c.dualOffsetDeg*D2R); // same pose convention as ViveNav
    }
    void next(Phase p, const char* s, uint32_t now) {phase=p;note=s;since=now;}
    Output tick(const Input& in) {
        Output out;
        if (phase==Phase::Done || phase==Phase::Fault) return out;
        if (phase==Phase::Waypoints) {
            if(in.viveNew) {
                navSample.lx=in.lx;navSample.ly=in.ly;navSample.rx=in.sx;navSample.ry=in.sy;
                navSample.lok=in.leftOk;navSample.rok=in.viveOk;navSample.at=in.now;navSample.valid=true;
            }
            auto o=waypoint.tick(navSample,in.now);
            // S3 auto-session accepts +/-700 cps. Scale both wheels together to preserve curvature.
            float peak=fmaxf(fabsf(o.left),fabsf(o.right));float gain=peak>700?700/peak:1;
            out.left=o.left*gain;out.right=o.right*gain;
            const auto& p=waypoint.pose();
            if(p.ok){C=mk(p.x,p.y);th=p.hdg*D2R;lastPose=in.now;}
            dist=waypoint.dist()/scale;err=waypoint.errDeg()*D2R;
            note=waypoint.index()==0?"Waypoint 1: (4978,4198)":waypoint.index()==1?"Waypoint 2: (3011,4150)":"Waypoint 3: white-line adjustment area";
            if(waypoint.state()==ViveNav::State::Fault){next(Phase::Fault,waypoint.reason(),in.now);return Output();}
            if(waypoint.state()==ViveNav::State::Done){
                c.turnSign=waypoint.calib().turnSign;
                next(Phase::TravelTurn,"White line reached: turn toward release position",in.now);
                return Output();
            }
            return out;
        }
        if (in.now-started>c.runTimeoutMs) {next(Phase::Fault,"Final approach / return time limit",in.now);return out;}
        if (in.viveNew && in.viveOk && in.leftOk) {
            C=mul(add(mk(in.sx,in.sy),mk(in.lx,in.ly)),0.5f);
            th=heading(mk(in.sx,in.sy),mk(in.lx,in.ly));lastPose=in.now;
        }
        if (phase!=Phase::Release && (!lastPose || in.now-lastPose>450)) {
            if(in.now-(lastPose?lastPose:started)>3500) next(Phase::Fault,"Straight A: dual Vive lost",in.now);
            return out;
        }
        Vec axle=sub(C,mul(unit(th),115.0f*scale));
        if (phase==Phase::TravelTurn || phase==Phase::TravelDrive) {
            Vec d=sub(finalAxle,axle);dist=norm(d)/scale;err=wrapRad(ang(d)-th);
            const bool positionReached = returnOnly ? dist<=60.0f : (fabsf(d.x)<=100.0f*scale && fabsf(d.y)<=100.0f*scale);
            if (positionReached) {next(Phase::FinalTurn,"Release position reached: align body",in.now);return out;}
            if (phase==Phase::TravelTurn) {
                if(fabsf(err)<=15*D2R) next(Phase::TravelDrive,"Straight to release position",in.now);
                else turn(err,out);
            } else drive(err,dist,out);
            return out;
        }
        if (phase==Phase::FinalTurn) {
            // Arrival is latched; rotating the forward-mounted Vive must not start another position chase.
            err=wrapRad(finalHeading-th);
            if(fabsf(err)<=15*D2R) {
                if(returnOnly) next(Phase::Done,"Returned and facing cube area",in.now);
                else {next(Phase::Release,"Aligned: open jaw",in.now);out.grip=Grip::OpenJaw;}
            }
            else turn(err,out);
        } else if(phase==Phase::Release) {
            if(in.jawOpenDone && in.now-since>=400) next(Phase::Done,"DONE: straight low goal A",in.now);
        }
        return out;
    }
    State state() const {
        switch(phase){case Phase::FinalTurn:return State::Face;case Phase::Release:return State::Release;
        case Phase::Done:return State::Done;case Phase::Fault:return State::Fault;
        default:return State::Goto;}
    }
    void turn(float e,Output& o) const {
        float v=fminf(c.turnCps,fmaxf(125.0f,fabsf(e)*150.0f));
        int s=(e>=0?1:-1)*(c.turnSign>=0?1:-1);o.left=-s*v;o.right=s*v;
    }
    void drive(float e,float mm,Output& o) const {
        float v=mm<250?c.approachCps:c.cruiseCps;
        float correction=clampf(e*160.0f,-v*0.65f,v*0.65f)*(c.turnSign>=0?1:-1);
        o.left=v-correction;o.right=v+correction;
    }
    ViveNav::Controller waypoint;
    ViveNav::Sample navSample;
    Config c; Phase phase=Phase::Done;
    Vec C,gateTarget,finalAxle;float scale=1,th=0,finalHeading=0,dist=0,err=0;
    uint32_t since=0,started=0,lastPose=0;bool returnOnly=false;
    const char* note="Straight A ready";
};
