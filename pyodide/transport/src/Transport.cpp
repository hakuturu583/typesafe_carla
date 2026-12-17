// typesafe_carla's in-process transport (carla/inproc/Transport.h) over
// mini-carla's C ABI (simulator/capi).
#include "carla/inproc/Transport.h"

#include "carla/Buffer.h"

#include <deque>
#include <map>
#include <memory>
#include <stdexcept>
#include <tuple>

extern "C" {
const void *mc_inproc_server(uint16_t port);
const void *mc_inproc_server_for_stream(uint16_t stream_port);
int32_t mc_inproc_call(const void *server, const uint8_t *req, size_t len, uint8_t **out, size_t *out_len);
void mc_inproc_free(uint8_t *p, size_t len);
void mc_inproc_subscribe(const void *server, uint32_t stream, uint64_t key,
                         void (*cb)(void *ctx, const uint8_t *data, size_t len), void *ctx);
void mc_inproc_unsubscribe(const void *server, uint32_t stream, uint64_t key);
int32_t mc_inproc_await_tick(const void *server);
void mc_inproc_server_release(const void *server);
}

namespace carla {
namespace inproc {

  namespace {

    struct Subscription {
      uint32_t stream_id;
      StreamCallback callback;
    };

    struct Pending {
      uint64_t key;
      std::string bytes;
    };

    struct State {
      std::map<uint64_t, std::shared_ptr<Subscription>> subscriptions;
      std::deque<Pending> pending;
      uint64_t next_key = 1;
      bool delivering = false;
    };

    ServerRef Own(const void *server) {
      if (server == nullptr) {
        return nullptr;
      }
      return ServerRef(server, [](const void *s) { mc_inproc_server_release(s); });
    }

    State &state() {
      static State *s = new State();  // never destroyed: callbacks may run at exit
      return *s;
    }

    void on_message(void *ctx, const uint8_t *data, size_t len) {
      state().pending.push_back({reinterpret_cast<uintptr_t>(ctx), std::string(reinterpret_cast<const char *>(data), len)});
    }

  } // namespace

  ServerRef Server(const std::string &, uint16_t port) {
    // Every host names this process's server for the port.
    return Own(mc_inproc_server(port));
  }

  ServerRef ServerForStream(uint16_t stream_port) {
    return Own(mc_inproc_server_for_stream(stream_port));
  }

  std::string Call(const void *server, const char *data, size_t size) {
    uint8_t *out = nullptr;
    size_t out_len = 0;
    const int32_t rc = mc_inproc_call(server, reinterpret_cast<const uint8_t *>(data), size, &out, &out_len);
    std::string bytes(reinterpret_cast<const char *>(out), out_len);
    mc_inproc_free(out, out_len);
    if (rc < 0) {
      throw std::runtime_error("mini-carla in-process: " + bytes);
    }
    Deliver();
    return bytes;
  }

  bool AwaitTick(const std::string &endpoint) {
    // carla::client::detail::Client's endpoint is "<host>:<port>".
    const auto colon = endpoint.rfind(':');
    if (colon == std::string::npos) {
      throw std::runtime_error("mini-carla in-process: no port in endpoint " + endpoint);
    }
    const auto port = static_cast<uint16_t>(std::stoul(endpoint.substr(colon + 1)));
    const ServerRef server = Server(endpoint.substr(0, colon), port);
    if (server == nullptr) {
      throw std::runtime_error("mini-carla in-process: no server for " + endpoint);
    }
    const bool ticked = mc_inproc_await_tick(server.get()) != 0;
    Deliver();
    return ticked;
  }

  uint64_t Subscribe(const void *server, uint32_t stream_id, StreamCallback callback) {
    auto &s = state();
    const uint64_t key = s.next_key++;
    s.subscriptions[key] = std::make_shared<Subscription>(Subscription{stream_id, std::move(callback)});
    mc_inproc_subscribe(server, stream_id, key, &on_message, reinterpret_cast<void *>(static_cast<uintptr_t>(key)));
    return key;
  }

  void Unsubscribe(const void *server, uint32_t stream_id, uint64_t key) {
    mc_inproc_unsubscribe(server, stream_id, key);
    state().subscriptions.erase(key);
  }

  void Deliver() {
    auto &s = state();
    if (s.delivering) {
      return;
    }
    s.delivering = true;
    try {
      while (!s.pending.empty()) {
        Pending p = std::move(s.pending.front());
        s.pending.pop_front();
        auto it = s.subscriptions.find(p.key);
        if (it == s.subscriptions.end()) {
          continue;  // unsubscribed since
        }
        auto sub = it->second;  // the callback may unsubscribe itself
        sub->callback(Buffer(reinterpret_cast<const unsigned char *>(p.bytes.data()), p.bytes.size()));
      }
    } catch (...) {
      s.delivering = false;
      throw;
    }
    s.delivering = false;
  }

} // namespace inproc
} // namespace carla
