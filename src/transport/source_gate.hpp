#pragma once
#include "source_open_queue.hpp"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <ros/ros.h>
#include <utility>

namespace xgc2_ros_visualizer {
class SourceGate {
 public:
  using Lease = std::shared_ptr<const std::atomic<bool>>;
  using OpenLease = std::function<std::shared_ptr<void>(const Lease&)>;
  using Open = std::function<std::shared_ptr<void>()>;

  explicit SourceGate(OpenLease open, std::string endpoint = {})
      : state_(std::make_shared<State>(std::move(open), std::move(endpoint))) {}
  explicit SourceGate(Open open, std::string endpoint = {})
      : SourceGate([open = std::move(open)](const Lease&) { return open(); }, std::move(endpoint)) {}
  SourceGate(const SourceGate&) = delete;
  SourceGate& operator=(const SourceGate&) = delete;
  ~SourceGate() { stop(); }
  void connect(const ros::SingleSubscriberPublisher&) { acquire(); }
  void disconnect(const ros::SingleSubscriberPublisher&) { release(); }
  void acquire() { if (recordDemand(true)) schedule(); }
  void release() { if (recordDemand(false)) schedule(); }

  // Member and shared demand linearize this transition under their locks,
  // then schedule the current state once both locks are released.
  bool recordDemand(bool acquire) {
    std::lock_guard<std::mutex> lock(state_->mutex);
    if (state_->stopped) return false;
    if (acquire) {
      if (++state_->count != 1) return false;
      state_->lease = std::make_shared<std::atomic<bool>>(true);
    } else {
      if (!state_->count || --state_->count != 0) return false;
      state_->lease->store(false);
      state_->lease.reset();
    }
    state_->due = Clock::now();
    state_->delay = std::chrono::milliseconds(100);
    return true;
  }

  void schedule() {
    std::lock_guard<std::mutex> lock(state_->mutex);
    state_->scheduleLocked();
  }

  // Retired member inputs own their callback state independently. Revoke now;
  // let the existing worker finish an open or drop the installed handle.
  void retire() {
    std::lock_guard<std::mutex> lock(state_->mutex);
    state_->revokeLocked();
    state_->scheduleLocked();
  }

  void stop() {
    std::shared_ptr<void> retired;
    std::unique_lock<std::mutex> lock(state_->mutex);
    if (state_->stopped) return;
    state_->revokeLocked();
    if (state_->queue) state_->queue->cancel(state_.get());
    state_->idle.wait(lock, [this] { return !state_->opening; });
    retired.swap(state_->input);
    state_->openedLease.reset();
  }

  std::shared_ptr<void> current() const {
    std::lock_guard<std::mutex> lock(state_->mutex);
    return state_->lease && state_->lease == state_->openedLease ? state_->input : nullptr;
  }

 private:
  using Clock = SourceOpenQueue::Clock;
  struct State : std::enable_shared_from_this<State> {
    State(OpenLease callback, std::string key) : open(std::move(callback)), endpoint(std::move(key)) {}

    void revokeLocked() {
      stopped = true;
      if (lease) lease->store(false);
      lease.reset();
      count = 0;
      due = Clock::now();
    }

    void scheduleLocked() {
      if (opening || lease == openedLease) {
        if (queue) queue->cancel(this);
        return;
      }
      auto self = shared_from_this();
      queue = &SourceOpenQueue::instance();
      queue->submit(this, endpoint, due, [self] { self->reconcile(); });
    }

    void reconcile() {
      std::unique_lock<std::mutex> lock(mutex);
      if (opening || lease == openedLease) return;
      if (Clock::now() < due) {
        scheduleLocked();
        return;
      }
      opening = true;
      auto retired = std::move(input);
      openedLease.reset();
      lock.unlock();
      retired.reset(); // Retract the old declaration before opening a replacement.
      lock.lock();
      Lease requested = lease;
      std::shared_ptr<void> opened;
      if (!stopped && requested) {
        lock.unlock();
        try { opened = open(requested); }
        catch (const std::exception& error) { ROS_WARN_STREAM("display input: " << error.what()); }
        catch (...) { ROS_WARN("display input open failed"); }
        lock.lock();
        if (requested == lease && !stopped) {
          if (opened) {
            input = std::move(opened);
            openedLease = requested;
          } else {
            due = Clock::now() + delay;
            delay = std::min(delay * 2, std::chrono::milliseconds(2000));
          }
        }
      }
      lock.unlock();
      opened.reset(); // A superseded in-flight open must release its SDK resource.
      lock.lock();
      opening = false;
      scheduleLocked();
      idle.notify_all();
    }

    const OpenLease open;
    const std::string endpoint;
    std::mutex mutex;
    std::condition_variable idle;
    std::shared_ptr<std::atomic<bool>> lease;
    Lease openedLease;
    std::shared_ptr<void> input;
    std::size_t count{0};
    bool stopped{false}, opening{false};
    SourceOpenQueue* queue{nullptr};
    std::chrono::milliseconds delay{100};
    Clock::time_point due{};
  };

  const std::shared_ptr<State> state_;
};
} // namespace xgc2_ros_visualizer
