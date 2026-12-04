#include "zenoh_input.hpp"
#include <zenoh.h>
#include <json/json.h>
#include <future>
#include <map>
#include <mutex>
#include <regex>
#include <stdexcept>
#include <utility>
namespace xgc2_ros_visualizer {
namespace {
struct Session {
  z_owned_session_t value;
  explicit Session(const std::string& endpoint) {
    Json::Value config(Json::objectValue);
    config["mode"]="client";
    config["listen"]["endpoints"]=Json::Value(Json::arrayValue);
    config["connect"]["endpoints"].append(endpoint);
    config["scouting"]["multicast"]["enabled"]=false;
    config["scouting"]["gossip"]["enabled"]=false;
    Json::StreamWriterBuilder writer;writer["indentation"]="";
    const auto document=Json::writeString(writer,config);
    z_owned_config_t c;
    if(zc_config_from_str(&c,document.c_str())<0) throw std::runtime_error("invalid Zenoh configuration");
    if(z_open(&value,z_move(c),nullptr)<0) throw std::runtime_error("cannot open Zenoh session");
  }
  ~Session() { z_drop(z_move(value)); }
};
std::shared_ptr<Session> sessionFor(const std::string& endpoint) {
  struct Entry {
    std::weak_ptr<Session> session;
    std::shared_future<std::shared_ptr<Session>> pending;
  };
  static std::mutex mutex;
  static std::map<std::string, Entry> sessions;
  std::promise<std::shared_ptr<Session>> owner;
  std::shared_future<std::shared_ptr<Session>> pending;
  {
    std::lock_guard<std::mutex> lock(mutex);
    for (auto it = sessions.begin(); it != sessions.end();) {
      if (!it->second.pending.valid() && it->second.session.expired()) it = sessions.erase(it);
      else ++it;
    }
    auto& entry = sessions[endpoint];
    if (auto existing = entry.session.lock()) return existing;
    pending = entry.pending;
    if (!pending.valid()) entry.pending = owner.get_future().share();
  }
  if (pending.valid()) return pending.get();
  try {
    auto created = std::make_shared<Session>(endpoint);
    {
      std::lock_guard<std::mutex> lock(mutex);
      auto& entry = sessions.at(endpoint);
      entry.session = created;
      entry.pending = {};
    }
    owner.set_value(created);
    return created;
  } catch (...) {
    {
      std::lock_guard<std::mutex> lock(mutex);
      sessions.erase(endpoint);
    }
    owner.set_exception(std::current_exception());
    throw;
  }
}
struct CallbackState { std::size_t max_bytes; ZenohInput::Callback callback; };
void onSample(z_loaned_sample_t* sample,void* context) noexcept {
  if(z_sample_kind(sample)!=Z_SAMPLE_KIND_PUT) return;
  const auto bytes=z_sample_payload(sample);
  const auto* state=static_cast<CallbackState*>(context);
  if(!bytes || z_bytes_len(bytes)==0 || z_bytes_len(bytes)>state->max_bytes) return;
  z_owned_slice_t slice;
  if(z_bytes_to_slice(bytes,&slice)<0) return;
  try { state->callback(z_slice_data(z_loan(slice)),z_slice_len(z_loan(slice))); } catch (...) {}
  z_drop(z_move(slice));
}
void onDrop(void* context) { delete static_cast<CallbackState*>(context); }
}
void validateZenohSource(const std::string& endpoint,const std::string& key, bool allow_tcp) {
  // The station router can use TCP. Other display transports keep the UDP contract.
  static const std::regex address("^(udp|tcp)/([A-Za-z0-9_.-]+|\\[[0-9A-Fa-f:]+\\]):([0-9]{1,5})$");
  const std::string address_part=endpoint.substr(0,endpoint.find('?'));
  std::smatch match;
  if(endpoint.size()>255 || !std::regex_match(address_part,match,address) ||
      (!allow_tcp && match[1] != "udp"))
    throw std::invalid_argument(allow_tcp ? "Zenoh connect must be an explicit TCP or UDP address and port"
                                         : "Zenoh connect must be an explicit UDP address and port");
  const auto port=std::stoul(match[3].str());
  if(port==0 || port>65535) throw std::invalid_argument("Zenoh connect port is invalid");
  if(key.empty() || key.size()>512 || key.find('*')!=std::string::npos) throw std::invalid_argument("Zenoh key must be exact");
  z_view_keyexpr_t expression;
  if(z_view_keyexpr_from_str(&expression,key.c_str())<0) throw std::invalid_argument("invalid Zenoh key");
}
struct ZenohInput::Impl {
  std::shared_ptr<Session> session;
  z_owned_subscriber_t subscriber;
  ~Impl() { z_drop(z_move(subscriber)); }
};
ZenohInput::ZenohInput(std::unique_ptr<Impl> impl):impl_(std::move(impl)) {}
ZenohInput::~ZenohInput()=default;
std::unique_ptr<ZenohInput> ZenohInput::open(const std::string& endpoint,const std::string& key,
                                             std::size_t max_bytes,Callback callback,bool allow_tcp) {
  validateZenohSource(endpoint,key,allow_tcp);
  if(!callback || !max_bytes) throw std::invalid_argument("Zenoh input requires a callback and a byte limit");
  auto session=sessionFor(endpoint);
  z_view_keyexpr_t expression;
  if(z_view_keyexpr_from_str(&expression,key.c_str())<0) throw std::invalid_argument("invalid Zenoh key");
  z_owned_closure_sample_t closure;
  z_closure(&closure,onSample,onDrop,new CallbackState{max_bytes,std::move(callback)});
  z_owned_subscriber_t subscriber;
  if(z_declare_subscriber(z_loan(session->value),&subscriber,z_loan(expression),z_move(closure),nullptr)<0)
    throw std::runtime_error("cannot declare Zenoh subscriber");
  std::unique_ptr<Impl> impl(new Impl{std::move(session),subscriber});
  return std::unique_ptr<ZenohInput>(new ZenohInput(std::move(impl)));
}
} // namespace xgc2_ros_visualizer
