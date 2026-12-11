#pragma once
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <vector>
#include <mutex>

class Go2Playback {
public:
    struct Point {double t;std::array<double,3> v;};
    std::vector<Point> points;
    std::atomic<int> outcome{0}; // 0 waiting; 1 running; 2 completed; 3 aborted
    std::atomic<bool> passive{false};
    std::atomic<double> elapsed{0}, start{-1};
    int phase=0; // Only accessed by RobotControl.
    bool manualMode=false;
    bool recoveryMode=false;
    std::atomic<bool> resumeReady{false};
    std::atomic<int> resumeCount{0};
    std::atomic<bool> advanceArmed{true};
    std::vector<std::string> policyOrder;
    std::atomic<int> roundIndex{0};
    std::atomic<bool> waitingManual{false};
    bool manualFinished=false; // RobotControl only.
    static double now(){return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();}
    Go2Playback() {
        if(const char* file=std::getenv("RL_SAR_MANUAL_ORDER")) {
            std::ifstream in(file);std::string name;
            if(!in)throw std::runtime_error("manual policy order missing");
            while(std::getline(in,name)) {
                if(name.empty() || name.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_")!=std::string::npos)
                    throw std::runtime_error("invalid manual policy name");
                if(std::find(policyOrder.begin(),policyOrder.end(),name)!=policyOrder.end())throw std::runtime_error("duplicate policy");
                policyOrder.push_back(name);
            }
            if(policyOrder.empty())throw std::runtime_error("empty manual policy order");
            manualMode=true;elapsed=-1;setenv("RL_SAR_GO2_POLICY",policyOrder.front().c_str(),1);
        }
        // GO2_BENCH_V3: opt-in guarded command input; old playback is unchanged.
        if(const char* file=std::getenv("RL_SAR_COMMAND_FILE")) commandPath=file;
        const char* mode=std::getenv("RL_SAR_POINT_GOAL");navMode=mode&&std::string(mode)=="1";
        if(manualMode && (commandPath.empty() || navMode))throw std::runtime_error("manual reset requires guarded trajectory mode");
        const char* recovery=std::getenv("RL_SAR_EXPERIENCE_RECOVERY");recoveryMode=recovery&&std::string(recovery)=="1";
        if(recoveryMode && !manualMode)throw std::runtime_error("experience recovery requires manual policy order");
        if(navMode) {
            if(commandPath.empty())throw std::runtime_error("point goal requires guarded command file");
            points={{0,{0,0,0}},{180,{0,0,0}}};
        } else {
        const char* path=std::getenv("RL_SAR_TRAJECTORY");if(!path||!*path)return;
        std::ifstream in(path);if(!in)throw std::runtime_error("trajectory missing");
        std::string line;std::getline(in,line);
        while(std::getline(in,line)) {
            if(line.empty())continue;std::stringstream ss(line);std::string cell;Point p;
            for(int j=0;j<4;++j){if(!std::getline(ss,cell,','))throw std::runtime_error("bad trajectory row");double value=std::stod(cell);if(!std::isfinite(value))throw std::runtime_error("nonfinite trajectory");if(j==0)p.t=value;else p.v[j-1]=value;}
            if(p.t<0||(!points.empty()&&p.t<=points.back().t)||std::abs(p.v[0])>.600001||std::abs(p.v[1])>.200001||std::abs(p.v[2])>.600001)throw std::runtime_error("trajectory time/limit violation");
            points.push_back(p);
        }
        if(points.size()<2||points.front().t!=0||points.back().t>600||points.front().v!=std::array<double,3>{0,0,0}||points.back().v!=std::array<double,3>{0,0,0})throw std::runtime_error("bad trajectory endpoints");
        }
        const char* status=std::getenv("RL_SAR_PLAYBACK_STATUS");if(!status||!*status)throw std::runtime_error("playback status path missing");
        statusPath=status;std::filesystem::create_directories(statusPath.parent_path());
        {std::ofstream probe(statusPath);if(!probe)throw std::runtime_error("cannot create playback status");probe<<"{\"outcome\":0,\"passive\":false,\"elapsed_s\":0}";}
        readCommand();
        writer=std::thread([this]{double flushed=0;while(!stopping){readCommand();if(now()-flushed>.1){save();flushed=now();}std::this_thread::sleep_for(std::chrono::milliseconds(20));}save();});
    }
    ~Go2Playback(){stopping=true;if(writer.joinable())writer.join();}
    bool enabled()const{return !points.empty();}
    bool guarded()const{return !commandPath.empty();}
    bool navigation()const{return navMode;}
    bool advanceRequested(){std::lock_guard<std::mutex> lock(commandMutex);return commandDone&&advanceArmed.load();}
    bool restartRequested(){std::lock_guard<std::mutex> lock(commandMutex);return commandRestart;}
    void resumeSamePolicy(){advanceArmed=false;waitingManual=false;manualFinished=false;elapsed=-1;start=-1;phase=0;++resumeCount;outcome=0;}
    bool nextManualPolicy() {
        advanceArmed=false; // A held/repeated confirmation cannot advance another round.
        waitingManual=false;
        if(roundIndex.load()+1>=int(policyOrder.size())){manualFinished=true;return false;}
        ++roundIndex;setenv("RL_SAR_GO2_POLICY",policyOrder[roundIndex.load()].c_str(),1);
        elapsed=-1;start=-1;phase=1;outcome=0;return true;
    }
    double recordedElapsed()const{return manualMode && (waitingManual || outcome!=1)?-1.:elapsed.load();}
    bool needsHeartbeat()const{return guarded() && (outcome.load()!=2 || !passive.load());}
    bool heartbeatHealthy(double t) {
        if(!guarded())return true;
        std::lock_guard<std::mutex> lock(commandMutex);
        return !invalidCommand && t-commandStamp<=.35 && commandStamp<=t+.05;
    }
    void begin(double t){start=t;outcome=1;}
    void abort(){outcome=3;}
    std::array<double,3> at(double t)const {
        if(t<=0)return points.front().v;if(t>=points.back().t)return {0,0,0};
        auto b=std::upper_bound(points.begin(),points.end(),t,[](double v,const Point& p){return v<p.t;});auto a=b-1;
        double f=(t-a->t)/(b->t-a->t);std::array<double,3> v{};for(int j=0;j<3;++j)v[j]=a->v[j]*(1-f)+b->v[j]*f;return v;
    }
    std::array<double,3> sample(double t) {
        if(outcome!=1)return {0,0,0};
        if(guarded()) {
            std::lock_guard<std::mutex> lock(commandMutex);
            if(invalidCommand || t-commandStamp>.35 || commandStamp>t+.05){abort();return {0,0,0};}
            if(navMode){elapsed=std::max(0.,t-start.load());if(elapsed>180){abort();return {0,0,0};}if(commandDone){outcome=2;return {0,0,0};}return commandVelocity;}
        }
        double e=std::max(0.,t-start.load());elapsed=std::min(e,points.back().t);
        if(e>=points.back().t){int expected=1;outcome.compare_exchange_strong(expected,2);return {0,0,0};}return at(e);
    }
private:
    std::filesystem::path commandPath;bool navMode=false;
    std::mutex commandMutex;double commandStamp=-1;long long commandSequence=-1;
    bool invalidCommand=true,commandDone=false,commandRestart=false;std::array<double,3> commandVelocity{0,0,0};
    void readCommand() {
        if(commandPath.empty())return;
        std::ifstream in(commandPath);double stamp=-1;long long sequence=-1;int done=0;std::array<double,3> velocity{};std::string extra;
        bool ok=bool(in>>stamp>>sequence>>velocity[0]>>velocity[1]>>velocity[2]>>done);
        ok=ok && !(in>>extra) && std::isfinite(stamp) && stamp>=0 && stamp<=now()+.05 && sequence>=0 && (done==0||done==1||(recoveryMode&&done==2));
        for(double value:velocity)ok=ok&&std::isfinite(value);
        ok=ok&&std::abs(velocity[0])<=.350001&&std::abs(velocity[1])<=.150001&&std::abs(velocity[2])<=.500001;
        if(done)ok=ok&&velocity==std::array<double,3>{0,0,0};
        std::lock_guard<std::mutex> lock(commandMutex);
        if(!ok){invalidCommand=true;return;}
        if(sequence>commandSequence && stamp>=commandStamp){commandSequence=sequence;commandStamp=stamp;commandVelocity=velocity;commandDone=done==1;commandRestart=done==2;if(done==0)advanceArmed=true;invalidCommand=false;}
    }
    std::filesystem::path statusPath;std::atomic<bool> stopping{false};std::thread writer;
    void save(){auto tmp=statusPath;tmp+=".tmp";{std::ofstream o(tmp);o<<"{\"outcome\":"<<outcome.load()<<",\"passive\":"<<(passive.load()?"true":"false")<<",\"navigation\":"<<(navMode?"true":"false")<<",\"manual_reset\":"<<(waitingManual.load()?"true":"false")<<",\"resume_ready\":"<<(resumeReady.load()?"true":"false")<<",\"resume_count\":"<<resumeCount.load()<<",\"round_index\":"<<roundIndex.load()<<",\"started_monotonic_s\":"<<start.load()<<",\"elapsed_s\":"<<elapsed.load()<<"}\n";}std::error_code ec;std::filesystem::rename(tmp,statusPath,ec);}
};
