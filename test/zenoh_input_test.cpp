#include "transport/zenoh_input.hpp"
#include "transport/source_gate.hpp"
#include <gtest/gtest.h>
#include <zenoh.h>
#include <atomic>
#include <chrono>
#include <future>
#include <thread>
using namespace xgc2_ros_visualizer;

namespace {
struct LinkCount {
  int total{0};
  int streamed{0};
  int datagram{0};
};
void countLink(z_loaned_link_t* link,void* context) {
  auto& count=*static_cast<LinkCount*>(context);
  ++count.total;
  if(z_link_is_streamed(link)) ++count.streamed;
  else ++count.datagram;
}
LinkCount waitForMixedLinks(z_owned_session_t& session) {
  LinkCount count;
  for(int i=0;i<200;++i) {
    count=LinkCount{};
    z_owned_closure_link_t closure;
    z_closure_link(&closure,countLink,nullptr,&count);
    EXPECT_EQ(0,z_info_links(z_loan(session),z_move(closure),nullptr));
    if(count.total>=2) break;
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  return count;
}
}

// One SDK router is a test fixture. Product acceptance additionally exercises
// the official zenohd in a separate isolated process.
TEST(ZenohInput, ExactKeyThroughSharedUdpRouterAndDemandRelease) {
  const char* router_config="{mode:'router',listen:{endpoints:['udp/127.0.0.1:17569?rel=1;mixed_rel=1;multistream=1']},scouting:{multicast:{enabled:false},gossip:{enabled:false}}}";
  z_owned_config_t rc; ASSERT_EQ(0,zc_config_from_str(&rc,router_config));
  z_owned_session_t router; ASSERT_EQ(0,z_open(&router,z_move(rc),nullptr));
  const char* config="{mode:'client',connect:{endpoints:['udp/127.0.0.1:17569?rel=1;mixed_rel=1;multistream=1']},scouting:{multicast:{enabled:false},gossip:{enabled:false}}}";
  z_owned_config_t c; ASSERT_EQ(0,zc_config_from_str(&c,config));
  z_owned_session_t session; ASSERT_EQ(0,z_open(&session,z_move(c),nullptr));
  z_view_keyexpr_t key; ASSERT_EQ(0,z_view_keyexpr_from_str(&key,"test/private/pose"));
  z_owned_publisher_t publisher; ASSERT_EQ(0,z_declare_publisher(z_loan(session),&publisher,z_loan(key),nullptr));
  const auto links=waitForMixedLinks(session);
  EXPECT_GE(links.total,2);
  EXPECT_GE(links.streamed,1);
  EXPECT_GE(links.datagram,1);
  std::atomic<int> delivered{0};
  auto input=ZenohInput::open("udp/127.0.0.1:17569?rel=1;mixed_rel=1;multistream=1","test/private/pose",4,[&](const std::uint8_t* data,std::size_t size) {
    if(size==3 && data[0]==1 && data[1]==2 && data[2]==3)++delivered;
  });
  auto put=[&](std::size_t size) {
    const std::uint8_t value[]={1,2,3,4,5};z_owned_bytes_t bytes;
    EXPECT_EQ(0,z_bytes_copy_from_buf(&bytes,value,size));
    EXPECT_EQ(0,z_publisher_put(z_loan(publisher),z_move(bytes),nullptr));
  };
  for(int i=0;i<100 && !delivered.load();++i) { put(3);std::this_thread::sleep_for(std::chrono::milliseconds(30)); }
  ASSERT_GT(delivered.load(),0);
  const auto before=delivered.load();
  for(int i=0;i<10;++i)put(5);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  EXPECT_EQ(before,delivered.load());
  input.reset();
  const auto after=delivered.load();
  for(int i=0;i<10;++i)put(3);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  EXPECT_EQ(after,delivered.load());
  z_drop(z_move(publisher));z_drop(z_move(session));z_drop(z_move(router));
}
TEST(ZenohInput, OnlyExplicitUdpEndpointsAndExactKeys) {
  EXPECT_NO_THROW(validateZenohSource("udp/192.0.2.1:7447","xgc/run/robot1/pose"));
  EXPECT_NO_THROW(validateZenohSource("udp/192.0.2.1:7447?rel=1;mixed_rel=1;multistream=1","xgc/run/robot1/pose"));
  EXPECT_THROW(validateZenohSource("tcp/192.0.2.1:7447","xgc/run/robot1/pose"),std::invalid_argument);
  EXPECT_THROW(validateZenohSource("udp/192.0.2.1:0","xgc/run/robot1/pose"),std::invalid_argument);
  EXPECT_THROW(validateZenohSource("udp/192.0.2.1:7447","xgc/**"),std::invalid_argument);
}

TEST(ZenohInput, OneContinuousLeaseRecoversWhenRouterStartsLate) {
  const std::string endpoint = "udp/127.0.0.1:17570";
  std::atomic<unsigned> attempts{0};
  std::promise<void> failed;
  SourceGate gate([&]() -> std::shared_ptr<void> {
    const auto attempt = ++attempts;
    try {
      return std::shared_ptr<ZenohInput>(ZenohInput::open(endpoint, "test/late/pose", 4,
          [](const std::uint8_t*, std::size_t) {}));
    } catch (...) {
      if (attempt == 1) failed.set_value();
      throw;
    }
  }, endpoint);
  gate.acquire();
  ASSERT_EQ(std::future_status::ready, failed.get_future().wait_for(std::chrono::seconds(10)));
  ASSERT_FALSE(gate.current());
  const auto config = "{mode:'router',listen:{endpoints:['" + endpoint +
      "']},scouting:{multicast:{enabled:false},gossip:{enabled:false}}}";
  z_owned_config_t rc;
  ASSERT_EQ(0, zc_config_from_str(&rc, config.c_str()));
  z_owned_session_t router;
  ASSERT_EQ(0, z_open(&router, z_move(rc), nullptr));
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(15);
  while (!gate.current() && std::chrono::steady_clock::now() < deadline)
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  EXPECT_TRUE(gate.current());
  EXPECT_GE(attempts.load(), 2u);
  gate.release();
  EXPECT_FALSE(gate.current());
  gate.stop();
  z_drop(z_move(router));
}

TEST(SourceGate, ReleasingAFailedLeaseCancelsItsRetry) {
  std::atomic<unsigned> attempts{0};
  std::promise<void> entered;
  SourceGate gate([&]() -> std::shared_ptr<void> {
    if (++attempts == 1) entered.set_value();
    return {};
  });
  gate.acquire();
  ASSERT_EQ(std::future_status::ready, entered.get_future().wait_for(std::chrono::seconds(2)));
  gate.release();
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  EXPECT_EQ(attempts.load(), 1u);
  EXPECT_FALSE(gate.current());
}
