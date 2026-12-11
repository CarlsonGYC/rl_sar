#pragma once
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <thread>
#include <vector>
#include <cmath>
#include <unistd.h>
#include <sstream>
#include <stdexcept>

// Control/DDS threads only hold the queue mutex briefly; disk I/O is outside it.
class Go2Recorder {
public:
    using Fields = std::vector<std::pair<std::string, std::vector<double>>>;
    struct Row { std::string kind, policy; double mono, wall; Fields fields; };
    static double monotonic() {
        return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    }
    static double walltime() {
        return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
    }
    template<class Values> static std::vector<double> values(const Values& a) {
        return std::vector<double>(a.begin(), a.end());
    }
    Go2Recorder(const std::string& policy_root) {
        const char* enabled = std::getenv("RL_SAR_RECORD");
        if (enabled && std::string(enabled) == "0") return;
        try {
            const char* base = std::getenv("RL_SAR_RECORD_DIR");
            auto root = base ? std::filesystem::path(base) : std::filesystem::path(policy_root).parent_path().parent_path()/"recordings";
            auto now = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
            std::tm tm{}; localtime_r(&now, &tm);
            std::ostringstream stamp; stamp << std::put_time(&tm,"%Y%m%d_%H%M%S") << "_" << getpid();
            directory = root/stamp.str(); std::filesystem::create_directories(directory);
            stream.open(directory/"telemetry.jsonl");
            if (!stream) throw std::runtime_error("cannot open telemetry");
            stream << std::setprecision(17);
            // Configuration/model identity is frozen before control threads start.
            std::filesystem::copy_file(std::filesystem::path(policy_root)/"base.yaml", directory/"base.yaml");
            for (auto& entry : std::filesystem::directory_iterator(policy_root)) {
                if (!entry.is_directory() || !std::filesystem::exists(entry.path()/"config.yaml")) continue;
                auto dest=directory/entry.path().filename(); std::filesystem::create_directory(dest);
                for (const auto& file : {"config.yaml", "policy.onnx", "export_receipt.json"})
                    if (std::filesystem::exists(entry.path()/file)) std::filesystem::copy_file(entry.path()/file,dest/file);
            }
            active=true; worker=std::thread([this]{writeLoop();});
            std::cout << "[RECORD] " << directory << std::endl;
        } catch (const std::exception& e) { std::cerr << "[RECORD] disabled: " << e.what() << std::endl; }
    }
    bool enabled()const{return active.load();}
    ~Go2Recorder() {
        if (!active) return;
        {std::lock_guard<std::mutex> lock(mutex); stopping=true;}
        cv.notify_one(); worker.join();
    }
    void record(std::string kind, std::string policy, Fields fields) {
        if (!active) return;
        Row row{std::move(kind),std::move(policy),monotonic(),walltime(),std::move(fields)};
        std::lock_guard<std::mutex> lock(mutex);
        if (queue.size()>=8192) {++dropped;return;}
        queue.push_back(std::move(row)); cv.notify_one();
    }
private:
    std::filesystem::path directory;
    std::ofstream stream;
    std::atomic<bool> active{false};
    std::atomic<unsigned long> dropped{0};
    std::mutex mutex; std::condition_variable cv; std::deque<Row> queue;
    bool stopping=false; std::thread worker;
    void writeLoop() {
        double flushed=monotonic(); unsigned long written=0;
        while (true) {
            std::deque<Row> rows;
            {std::unique_lock<std::mutex> lock(mutex);cv.wait_for(lock,std::chrono::milliseconds(200),[this]{return stopping||!queue.empty();});
             rows.swap(queue); if(stopping&&rows.empty()) break;}
            for (auto& row:rows) {
                stream << "{\"type\":" << std::quoted(row.kind) << ",\"policy\":" << std::quoted(row.policy)
                       << ",\"monotonic_s\":" << row.mono << ",\"unix_s\":" << row.wall;
                for (auto& field:row.fields) {
                    stream << ',' << std::quoted(field.first) << ":[";
                    for(size_t i=0;i<field.second.size();++i) {if(i)stream<<',';if(std::isfinite(field.second[i]))stream<<field.second[i];else stream<<"null";}
                    stream << ']';
                }
                stream << "}\n"; ++written;
            }
            if(monotonic()-flushed>=1) {
                stream.flush(); std::ofstream status(directory/"writer_status.json");
                status<<"{\"written\":"<<written<<",\"dropped\":"<<dropped.load()<<",\"io_ok\":"<<(stream.good()?"true":"false")<<"}\n";
                flushed=monotonic();
                if(!stream.good()){std::cerr<<"[RECORD] disk write failed; recording disabled"<<std::endl;}
            }
        }
        stream.flush();std::ofstream status(directory/"writer_status.json");
        status<<"{\"written\":"<<written<<",\"dropped\":"<<dropped.load()<<",\"io_ok\":"<<(stream.good()?"true":"false")<<"}\n";
    }
};
