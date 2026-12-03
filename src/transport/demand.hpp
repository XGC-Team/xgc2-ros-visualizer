#pragma once
#include "source_gate.hpp"
#include <array>
#include <functional>
#include <memory>
#include <map>
#include <mutex>
#include <vector>
namespace xgc2_ros_visualizer {
// The downstream ROS publisher event is the demand boundary. Closing a token
// revokes its entire contribution, so delayed disconnect events from an old
// publisher cannot affect a replacement publisher.
class DemandToken {
 public:
  explicit DemandToken(std::function<void(int)> adjust) : adjust_(std::move(adjust)) {}
  void connect(const ros::SingleSubscriberPublisher&) {
    std::lock_guard<std::mutex> lock(mutex_);if(!active_)return;
    ++count_; adjust_(1);
  }
  void disconnect(const ros::SingleSubscriberPublisher&) {
    std::lock_guard<std::mutex> lock(mutex_);if(!active_ || !count_)return;
    --count_;adjust_(-1);
  }
  void close() {
    std::lock_guard<std::mutex> lock(mutex_);if(!active_)return;
    active_=false;if(count_)adjust_(-count_);count_=0;
  }
  ~DemandToken() { close(); }
 private:
  std::mutex mutex_;std::function<void(int)> adjust_;int count_{0};bool active_{true};
};
enum class SharedOutput { Scene3D, ArIdentity, ArHeight };

using ChangedGates = std::vector<std::shared_ptr<SourceGate>>;

inline void scheduleGates(const ChangedGates& gates) {
  for (const auto& gate : gates) gate->schedule();
}

class MemberDemand final {
 public:
  explicit MemberDemand(bool fs150,bool ar_allowed=true) : fs150_(fs150),ar_allowed_(ar_allowed) {}

  void add(const std::string& source, std::shared_ptr<SourceGate> gate) {
    ChangedGates changed;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (stopped_) return;
      gates_.push_back({source, std::move(gate), false});
      reconcile(changed);
    }
    scheduleGates(changed);
  }

  void path(bool ar, int delta) {
    ChangedGates changed;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      (ar ? ar_count_ : pose_count_) += delta;
      reconcile(changed);
    }
    scheduleGates(changed);
  }

  void recordShared(bool scene, bool ar_identity, bool ar_height, ChangedGates& changed) {
    std::lock_guard<std::mutex> lock(mutex_);
    scene_ = scene;
    shared_pose_ = scene || (ar_allowed_ && !fs150_ && ar_identity);
    shared_ar_pose_ = ar_allowed_ && fs150_ && (ar_identity || ar_height);
    reconcile(changed);
  }

  void stop() {
    std::vector<Entry> retired;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stopped_ = true;
      for (auto& entry : gates_) {
        if (entry.active) entry.gate->recordDemand(false);
      }
      retired.swap(gates_);
    }
    for (const auto& entry : retired) entry.gate->retire();
  }

 private:
  struct Entry { std::string source; std::shared_ptr<SourceGate> gate; bool active; };
  void reconcile(ChangedGates& changed) {
    for (auto& entry : gates_) {
      bool wanted = scene_;
      if (entry.source == "pose") wanted = shared_pose_ || pose_count_ > 0;
      if (entry.source == "arPose") wanted = shared_ar_pose_ || ar_count_ > 0;
      if (wanted == entry.active) continue;
      entry.active = wanted;
      if (entry.gate->recordDemand(wanted)) changed.push_back(entry.gate);
    }
  }

  std::mutex mutex_;
  std::vector<Entry> gates_;
  const bool fs150_, ar_allowed_;
  int pose_count_{0}, ar_count_{0};
  bool scene_{false}, shared_pose_{false}, shared_ar_pose_{false}, stopped_{false};
};

class SharedDemand final {
 public:
  void add(const std::shared_ptr<MemberDemand>& member) {
    ChangedGates changed;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      members_[member.get()] = member;
      update(*member, changed);
    }
    scheduleGates(changed);
  }
  void remove(const std::shared_ptr<MemberDemand>& member) {
    std::lock_guard<std::mutex> lock(mutex_);
    members_.erase(member.get());
  }
  void adjust(SharedOutput output, int delta) {
    ChangedGates changed;
    // A last member reference can tear down SDK handles when it is destroyed.
    std::vector<std::shared_ptr<MemberDemand>> members;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      auto& count = counts_[static_cast<std::size_t>(output)];
      const bool previous = count > 0;
      count += delta;
      if (previous == (count > 0)) return;
      for (auto it = members_.begin(); it != members_.end();) {
        if (auto member = it->second.lock()) {
          update(*member, changed);
          members.push_back(std::move(member));
          ++it;
        } else {
          it = members_.erase(it);
        }
      }
    }
    scheduleGates(changed);
  }

 private:
  void update(MemberDemand& member, ChangedGates& changed) const {
    member.recordShared(counts_[static_cast<std::size_t>(SharedOutput::Scene3D)] > 0,
                        counts_[static_cast<std::size_t>(SharedOutput::ArIdentity)] > 0,
                        counts_[static_cast<std::size_t>(SharedOutput::ArHeight)] > 0, changed);
  }
  std::mutex mutex_;
  std::map<MemberDemand*,std::weak_ptr<MemberDemand>> members_;
  std::array<int, 3> counts_{};
};
} // namespace xgc2_ros_visualizer
