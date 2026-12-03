#pragma once
#include <algorithm>
#include <array>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <iterator>
#include <list>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <unordered_map>

namespace xgc2_ros_visualizer {

// At most one pending reconciliation per gate. Gates sharing a Zenoh endpoint
// take turns so they cannot occupy both workers waiting for the same session.
class SourceOpenQueue {
 public:
  using Clock = std::chrono::steady_clock;
  static SourceOpenQueue& instance() {
    static SourceOpenQueue queue;
    return queue;
  }

  void submit(const void* gate, const std::string& endpoint, Clock::time_point due,
              std::function<void()> run) {
    std::lock_guard<std::mutex> lock(mutex_);
    auto found = pending_.find(gate);
    if (found != pending_.end()) {
      found->second->due = due;
    } else {
      jobs_.push_back({gate, endpoint, due, std::move(run)});
      pending_.emplace(gate, std::prev(jobs_.end()));
    }
    changed_.notify_all();
  }

  // At process shutdown, finish SDK cleanup while the ROS runtime is still alive.
  void drain() {
    std::unique_lock<std::mutex> lock(mutex_);
    changed_.wait(lock, [this] { return jobs_.empty() && running_ == 0; });
  }

  void cancel(const void* gate) {
    std::lock_guard<std::mutex> lock(mutex_);
    auto found = pending_.find(gate);
    if (found == pending_.end()) return;
    jobs_.erase(found->second);
    pending_.erase(found);
    changed_.notify_all();
  }

 private:
  struct Job {
    const void* gate;
    std::string endpoint;
    Clock::time_point due;
    std::function<void()> run;
  };
  SourceOpenQueue() {
    for (auto& worker : workers_) worker = std::thread(&SourceOpenQueue::loop, this);
  }
  ~SourceOpenQueue() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stopped_ = true;
      changed_.notify_all();
    }
    for (auto& worker : workers_) worker.join();
  }

  void loop() {
    std::unique_lock<std::mutex> lock(mutex_);
    while (!stopped_) {
      auto next = Clock::time_point::max();
      auto ready = jobs_.begin();
      const auto now = Clock::now();
      for (; ready != jobs_.end(); ++ready) {
        if (busy_.count(ready->endpoint)) continue;
        if (ready->due <= now) break;
        next = std::min(next, ready->due);
      }
      if (ready == jobs_.end()) {
        if (next == Clock::time_point::max()) changed_.wait(lock);
        else changed_.wait_until(lock, next);
        continue;
      }
      Job job = std::move(*ready);
      pending_.erase(job.gate);
      jobs_.erase(ready);
      if (!job.endpoint.empty()) busy_.insert(job.endpoint);
      ++running_;
      lock.unlock();
      job.run();
      job.run = {}; // Release captures before reacquiring the queue lock.
      lock.lock();
      --running_;
      if (!job.endpoint.empty()) busy_.erase(job.endpoint);
      changed_.notify_all();
    }
  }

  std::mutex mutex_;
  std::condition_variable changed_;
  std::list<Job> jobs_;
  std::unordered_map<const void*, std::list<Job>::iterator> pending_;
  std::set<std::string> busy_;
  std::size_t running_{0};
  bool stopped_{false};
  std::array<std::thread, 2> workers_;
};
} // namespace xgc2_ros_visualizer
