// Per-scan stage timing for LeGO-LOAM (added by this repo, not upstream).
//
// Each node keeps one ScanTimer. Per processed scan it calls begin(), mark(i) after
// stage i, and end(stamp). Times are wall-clock (std::chrono::steady_clock), so they
// do not depend on use_sim_time or the rosbag playback rate. Results:
//   <fileDirectory>timing_<node>.csv          one row per scan: stamp, ms per stage, total
//   <fileDirectory>timing_<node>_summary.txt  n, mean, median, p95, max per column
// The summary is also printed to stdout when the node exits (rosnode kill or Ctrl-C).
#pragma once

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <string>
#include <vector>

class ScanTimer {
public:
    ScanTimer(const std::string& dir, const std::string& node, const std::vector<std::string>& stages)
        : node_(node), stages_(stages), cols_(stages.size() + 1), csvPath_(dir + "timing_" + node + ".csv"),
          summaryPath_(dir + "timing_" + node + "_summary.txt") {
        csv_ = std::fopen(csvPath_.c_str(), "w");
        if (csv_) {
            std::fprintf(csv_, "stamp");
            for (const auto& s : stages_) std::fprintf(csv_, ",%s_ms", s.c_str());
            std::fprintf(csv_, ",total_ms\n");
        } else {
            std::fprintf(stderr, "[timing] cannot write %s\n", csvPath_.c_str());
        }
        row_.assign(cols_, 0.0);
    }

    ~ScanTimer() {
        if (csv_) std::fclose(csv_);
        writeSummary();
    }

    void begin() {
        t0_ = last_ = Clock::now();
        std::fill(row_.begin(), row_.end(), 0.0);
        open_ = true;
    }

    // Time since the previous mark (or begin) is added to stage i.
    void mark(size_t i) {
        if (!open_ || i >= stages_.size()) return;
        Clock::time_point now = Clock::now();
        row_[i] += ms(last_, now);
        last_ = now;
    }

    // Drop the current scan (e.g. a node returned before doing the timed work).
    void cancel() { open_ = false; }

    void end(double stamp) {
        if (!open_) return;
        open_ = false;
        row_[cols_ - 1] = ms(t0_, Clock::now());
        data_.push_back(row_);
        if (csv_) {
            std::fprintf(csv_, "%.6f", stamp);
            for (double v : row_) std::fprintf(csv_, ",%.3f", v);
            std::fprintf(csv_, "\n");
            if (data_.size() % 50 == 0) std::fflush(csv_);
        }
    }

private:
    typedef std::chrono::steady_clock Clock;

    static double ms(Clock::time_point a, Clock::time_point b) {
        return std::chrono::duration<double, std::milli>(b - a).count();
    }

    void writeSummary() const {
        std::string text = "[timing] " + node_ + ": " + std::to_string(data_.size()) + " scans, ms per scan\n";
        char line[256];
        std::snprintf(line, sizeof(line), "  %-22s %8s %8s %8s %8s\n", "stage", "mean", "median", "p95", "max");
        text += line;
        for (size_t c = 0; c < cols_ && !data_.empty(); ++c) {
            std::vector<double> v;
            v.reserve(data_.size());
            for (const auto& r : data_) v.push_back(r[c]);
            std::sort(v.begin(), v.end());
            double mean = 0;
            for (double x : v) mean += x;
            mean /= v.size();
            const std::string& name = c + 1 < cols_ ? stages_[c] : std::string("total");
            std::snprintf(line, sizeof(line), "  %-22s %8.2f %8.2f %8.2f %8.2f\n", name.c_str(), mean,
                          v[v.size() / 2], v[std::min(v.size() - 1, (size_t)(0.95 * v.size()))], v.back());
            text += line;
        }
        std::fputs(text.c_str(), stdout);
        std::fflush(stdout);
        if (FILE* f = std::fopen(summaryPath_.c_str(), "w")) {
            std::fputs(text.c_str(), f);
            std::fclose(f);
        }
    }

    std::string node_;
    std::vector<std::string> stages_;
    size_t cols_;
    std::string csvPath_, summaryPath_;
    FILE* csv_ = nullptr;
    std::vector<double> row_;
    std::vector<std::vector<double>> data_;
    Clock::time_point t0_, last_;
    bool open_ = false;
};
