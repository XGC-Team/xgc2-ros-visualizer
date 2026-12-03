#include "transport/demand.hpp"
#include <gtest/gtest.h>
#include <atomic>
#include <chrono>
#include <future>
#include <memory>
#include <thread>
using namespace xgc2_ros_visualizer;
namespace {
using namespace std::chrono_literals;
template<class Predicate>
bool waitFor(Predicate ready) {
  const auto until = std::chrono::steady_clock::now() + 2s;
  while (!ready()) {
    if (std::chrono::steady_clock::now() >= until) return false;
    std::this_thread::sleep_for(1ms);
  }
  return true;
}
struct Resource {
  Resource(int value,std::atomic<int>* destroyed):value(value),destroyed(destroyed) {}
  ~Resource() { ++*destroyed; }
  int value;
  std::atomic<int>* destroyed;
};
TEST(SourceGate, OneActivationPerDemandPeriodAndLastReleaseDestroysIt) {
  std::atomic<int> opens{0},destroyed{0};
  SourceGate gate([&]() -> std::shared_ptr<void> {
    return std::shared_ptr<Resource>(new Resource(++opens,&destroyed));
  });
  EXPECT_EQ(nullptr,gate.current());
  gate.acquire();
  ASSERT_TRUE(waitFor([&]{ return gate.current(); }));
  auto first=gate.current();
  ASSERT_TRUE(first);
  EXPECT_EQ(1,opens);
  EXPECT_EQ(1,std::static_pointer_cast<Resource>(first)->value);
  gate.acquire();
  EXPECT_EQ(1,opens);
  EXPECT_EQ(first,gate.current());
  auto held=gate.current();
  first.reset();
  gate.release();
  gate.release();
  EXPECT_EQ(nullptr,gate.current());
  EXPECT_EQ(0,destroyed);   // an in-flight callback/publish still owns this activation
  held.reset();
  EXPECT_TRUE(waitFor([&]{ return destroyed == 1; }));
  gate.acquire();
  ASSERT_TRUE(waitFor([&]{ return gate.current(); }));
  auto second=gate.current();
  ASSERT_TRUE(second);
  EXPECT_EQ(2,opens);
  EXPECT_EQ(2,std::static_pointer_cast<Resource>(second)->value);
  second.reset();
  gate.stop();
  EXPECT_EQ(nullptr,gate.current());
  EXPECT_EQ(2,destroyed);
  gate.acquire();
  EXPECT_EQ(2,opens);       // stop rejects late demand
}
TEST(SourceGate, StopDropsCountAndActivation) {
  std::atomic<int> opens{0},destroyed{0};
  SourceGate gate([&]() -> std::shared_ptr<void> {
    return std::shared_ptr<Resource>(new Resource(++opens,&destroyed));
  });
  gate.acquire();
  gate.acquire();
  ASSERT_TRUE(waitFor([&]{ return gate.current(); }));
  gate.stop();
  EXPECT_EQ(nullptr,gate.current());
  EXPECT_EQ(1,destroyed);
  gate.release();
  gate.release();
  EXPECT_EQ(nullptr,gate.current());
  EXPECT_EQ(1,destroyed);
}
TEST(ViewDemand, LateMemberPathsAndRetirementHaveIndependentLifetimes) {
  auto gate = [] {
    return std::make_shared<SourceGate>([] { return std::make_shared<int>(1); });
  };
  SharedDemand views;
  views.adjust(SharedOutput::ArIdentity, 1);
  auto member = std::make_shared<MemberDemand>(true);
  views.add(member);
  auto pose = gate();
  auto ar_pose = gate();
  auto state = gate();
  member->add("pose", pose);
  member->add("arPose", ar_pose);
  member->add("state", state);
  EXPECT_FALSE(pose->current());
  EXPECT_TRUE(waitFor([&]{ return ar_pose->current(); }));
  EXPECT_FALSE(state->current());

  member->path(true, 1);
  views.adjust(SharedOutput::ArIdentity, -1);
  EXPECT_TRUE(waitFor([&]{ return ar_pose->current(); }));
  member->path(false, 1);
  EXPECT_TRUE(waitFor([&]{ return pose->current(); }));
  EXPECT_FALSE(state->current());
  member->path(true, -1);
  EXPECT_FALSE(ar_pose->current());

  views.adjust(SharedOutput::Scene3D, 1);
  views.adjust(SharedOutput::Scene3D, 1);
  member->path(false, -1);
  views.adjust(SharedOutput::Scene3D, -1);
  EXPECT_TRUE(waitFor([&]{ return pose->current(); }));
  EXPECT_TRUE(waitFor([&]{ return state->current(); }));
  EXPECT_FALSE(ar_pose->current());
  views.remove(member);
  member->stop();
  EXPECT_FALSE(pose->current());
  EXPECT_FALSE(state->current());

  auto replacement = std::make_shared<MemberDemand>(true);
  auto replacement_ar = gate();
  auto replacement_pose = gate();
  replacement->add("arPose", replacement_ar);
  replacement->add("pose", replacement_pose);
  views.add(replacement);
  EXPECT_TRUE(waitFor([&]{ return replacement_pose->current(); }));
  EXPECT_FALSE(replacement_ar->current());
  views.adjust(SharedOutput::Scene3D, -1);
  EXPECT_FALSE(replacement_pose->current());
}

TEST(ViewDemand, BlockedOpenAllowsReleaseRolloverAndAnUnrelatedHealthyEndpoint) {
  std::promise<void> unblock;
  auto barrier = unblock.get_future().share();
  std::promise<SourceGate::Lease> entered;
  auto first_lease = entered.get_future();
  std::atomic<int> opens{0}, second_opens{0};
  auto slow = std::make_shared<SourceGate>([&](const SourceGate::Lease& lease) {
    const int attempt = ++opens;
    if (attempt == 1) {
      entered.set_value(lease);
      barrier.wait_for(5s);
    }
    return std::make_shared<int>(attempt);
  }, "unavailable");
  auto same_endpoint = std::make_shared<SourceGate>([&] {
    ++second_opens;
    return std::make_shared<int>(1);
  }, "unavailable");
  auto healthy = std::make_shared<SourceGate>([] { return std::make_shared<int>(7); }, "healthy");
  auto member = std::make_shared<MemberDemand>(true);
  auto other = std::make_shared<MemberDemand>(true);
  member->add("arPose", slow);
  member->add("arPose", same_endpoint);
  other->add("pose", healthy);
  SharedDemand views;
  views.add(member);
  views.add(other);
  auto acquire = std::async(std::launch::async, [&]{ views.adjust(SharedOutput::ArIdentity, 1); });
  ASSERT_EQ(std::future_status::ready, first_lease.wait_for(2s));
  ASSERT_EQ(std::future_status::ready, acquire.wait_for(2s));

  // Renew before the original open returns, then activate a different endpoint
  // through the same shared demand object. Neither demand lock can wait for I/O.
  auto change = std::async(std::launch::async, [&]{
    views.adjust(SharedOutput::ArIdentity, -1);
    member->path(true, 1);
    views.adjust(SharedOutput::Scene3D, 1);
  });
  ASSERT_EQ(std::future_status::ready, change.wait_for(2s));
  EXPECT_FALSE(first_lease.get()->load());
  EXPECT_FALSE(slow->current());
  EXPECT_TRUE(waitFor([&]{ return healthy->current(); }));
  EXPECT_EQ(0, second_opens.load());
  unblock.set_value();
  ASSERT_TRUE(waitFor([&]{ return slow->current(); }));
  EXPECT_EQ(2, *std::static_pointer_cast<int>(slow->current()));
  EXPECT_TRUE(waitFor([&]{ return same_endpoint->current(); }));
}

TEST(SourceGate, RetiredMemberOwnsAndDropsALateSuccessfulOpen) {
  std::promise<void> unblock;
  auto barrier=unblock.get_future().share();
  std::promise<SourceGate::Lease> entered;
  auto opening=entered.get_future();
  std::atomic<int> destroyed{0};
  {
    SourceGate gate([&](const SourceGate::Lease& lease) {
      entered.set_value(lease);
      EXPECT_EQ(std::future_status::ready,barrier.wait_for(3s));
      return std::make_shared<Resource>(1,&destroyed);
    }, "retiring");
    gate.acquire();
    ASSERT_EQ(std::future_status::ready,opening.wait_for(2s));
    auto lease=opening.get();
    gate.retire();
    EXPECT_FALSE(lease->load());
    EXPECT_FALSE(gate.current());
  }
  EXPECT_EQ(0,destroyed.load());
  unblock.set_value();
  SourceOpenQueue::instance().drain();
  EXPECT_EQ(1,destroyed.load());
}

TEST(ViewDemand, MemberStopAndBlockingRetractionLeaveDemandLocksAvailable) {
  std::promise<void> dropping, unblock;
  const auto barrier = unblock.get_future().share();
  auto slow = std::make_shared<SourceGate>([&] {
    return std::shared_ptr<int>(new int(1), [&](int* item) {
      dropping.set_value();
      barrier.wait_for(5s);
      delete item;
    });
  }, "retiring");
  auto healthy = std::make_shared<SourceGate>([] { return std::make_shared<int>(1); }, "other");
  auto member = std::make_shared<MemberDemand>(true);
  auto other = std::make_shared<MemberDemand>(true);
  member->add("arPose", slow);
  other->add("pose", healthy);
  SharedDemand views;
  views.add(member);
  views.add(other);
  views.adjust(SharedOutput::ArIdentity, 1);
  ASSERT_TRUE(waitFor([&]{ return slow->current(); }));

  auto release = std::async(std::launch::async, [&]{ views.adjust(SharedOutput::ArIdentity, -1); });
  ASSERT_EQ(std::future_status::ready, dropping.get_future().wait_for(2s));
  ASSERT_EQ(std::future_status::ready, release.wait_for(2s));
  auto stop = std::async(std::launch::async, [&]{ member->stop(); });
  auto activate = std::async(std::launch::async, [&]{
    member->path(false, 1);
    views.remove(member);
    views.adjust(SharedOutput::Scene3D, 1);
  });
  EXPECT_EQ(std::future_status::ready, activate.wait_for(2s));
  EXPECT_TRUE(waitFor([&]{ return healthy->current(); }));
  EXPECT_EQ(std::future_status::ready, stop.wait_for(2s));
  unblock.set_value();
  SourceOpenQueue::instance().drain();
}

}
int main(int argc,char** argv) {testing::InitGoogleTest(&argc,argv);return RUN_ALL_TESTS();}
