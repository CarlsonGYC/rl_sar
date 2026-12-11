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

class Go2Playback {
public:
    struct Point {double t;std::array<double,3> v;};
    std::vector<Point> points;
    std::atomic<int> outcome{0}; // 0 waiting; 1 running; 2 completed; 3 aborted
    std::atomic<bool> passive{false};
    std::atomic<double> elapsed{0}, start{-1};
    int phase=0; // Only accessed by RobotControl.
    static double now(){return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();}
    Go2Playback() {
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
        const char* status=std::getenv("RL_SAR_PLAYBACK_STATUS");if(!status||!*status)throw std::runtime_error("playback status path missing");
        statusPath=status;std::filesystem::create_directories(statusPath.parent_path());
        {std::ofstream probe(statusPath);if(!probe)throw std::runtime_error("cannot create playback status");probe<<"{\"outcome\":0,\"passive\":false,\"elapsed_s\":0}";}
        writer=std::thread([this]{while(!stopping){save();std::this_thread::sleep_for(std::chrono::milliseconds(100));}save();});
    }
    ~Go2Playback(){stopping=true;if(writer.joinable())writer.join();}
    bool enabled()const{return !points.empty();}
    void begin(double t){start=t;outcome=1;}
    void abort(){outcome=3;}
    std::array<double,3> at(double t)const {
        if(t<=0)return points.front().v;if(t>=points.back().t)return {0,0,0};
        auto b=std::upper_bound(points.begin(),points.end(),t,[](double v,const Point& p){return v<p.t;});auto a=b-1;
        double f=(t-a->t)/(b->t-a->t);std::array<double,3> v{};for(int j=0;j<3;++j)v[j]=a->v[j]*(1-f)+b->v[j]*f;return v;
    }
    std::array<double,3> sample(double t) {
        if(outcome!=1)return {0,0,0};double e=std::max(0.,t-start.load());elapsed=std::min(e,points.back().t);
        if(e>=points.back().t){int expected=1;outcome.compare_exchange_strong(expected,2);return {0,0,0};}return at(e);
    }
private:
    std::filesystem::path statusPath;std::atomic<bool> stopping{false};std::thread writer;
    void save(){auto tmp=statusPath;tmp+=".tmp";{std::ofstream o(tmp);o<<"{\"outcome\":"<<outcome.load()<<",\"passive\":"<<(passive.load()?"true":"false")<<",\"elapsed_s\":"<<elapsed.load()<<"}\n";}std::error_code ec;std::filesystem::rename(tmp,statusPath,ec);}
};
