// Shadows LibCarla's carla/streaming/Client.h in typesafe_carla's
// WebAssembly build (carla/inproc/Transport.h). Same interface; instead of
// one TCP connection per stream, a subscription to the in-process server's
// stream, whose messages are delivered when the RPC that produced them
// returns.
#pragma once

#include "carla/Buffer.h"
#include "carla/inproc/Transport.h"
#include "carla/streaming/Token.h"
#include "carla/streaming/detail/Token.h"  // LibCarla reaches detail::token_type through this header

#include <cstring>
#include <map>
#include <string>
#include <utility>

namespace carla {
namespace streaming {

  class Client {
  public:

    Client() = default;

    explicit Client(const std::string &fallback_address)
      : _fallback_address(fallback_address) {}

    ~Client() {
      Stop();
    }

    template <typename Functor>
    void Subscribe(const Token &token, Functor &&callback) {
      // carla::streaming::detail::token_data: stream id (u32), port (u16), ...
      uint32_t stream_id;
      uint16_t port;
      std::memcpy(&stream_id, token.data.data(), sizeof(stream_id));
      std::memcpy(&port, token.data.data() + 4, sizeof(port));
      inproc::ServerRef server = inproc::ServerForStream(port);
      if (server == nullptr) {
        throw std::runtime_error("mini-carla in-process: no server streams on port " + std::to_string(port));
      }
      UnSubscribe(token);  // a second subscription to a stream replaces the first
      auto key = inproc::Subscribe(server.get(), stream_id, std::forward<Functor>(callback));
      _subscriptions[stream_id] = {std::move(server), key};
    }

    void UnSubscribe(const Token &token) {
      uint32_t stream_id;
      std::memcpy(&stream_id, token.data.data(), sizeof(stream_id));
      auto it = _subscriptions.find(stream_id);
      if (it != _subscriptions.end()) {
        inproc::Unsubscribe(it->second.first.get(), stream_id, it->second.second);
        _subscriptions.erase(it);
      }
    }

    void Run() {}

    void AsyncRun(size_t) {}

    void Stop() {
      for (auto &s : _subscriptions) {
        inproc::Unsubscribe(s.second.first.get(), s.first, s.second.second);
      }
      _subscriptions.clear();
    }

  private:

    std::string _fallback_address;

    std::map<uint32_t, std::pair<inproc::ServerRef, uint64_t>> _subscriptions;
  };

} // namespace streaming
} // namespace carla
