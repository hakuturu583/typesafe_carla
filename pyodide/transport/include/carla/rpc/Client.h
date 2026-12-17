// Shadows LibCarla's carla/rpc/Client.h in typesafe_carla's WebAssembly
// build (carla/inproc/Transport.h). Same interface; the rpclib client and
// its socket are replaced by an in-process call that carries the same
// msgpack-rpc bytes.
#pragma once

#include "carla/inproc/Transport.h"
#include "carla/rpc/Metadata.h"

#include <rpc/msgpack.hpp>
#include <rpc/nonstd/optional.hpp>
#include <rpc/rpc_error.h>

#include <memory>
#include <stdexcept>
#include <string>
#include <tuple>

namespace carla {
namespace rpc {

  class Client {
  public:

    Client(const std::string &host, uint16_t port)
      : _server(inproc::Server(host, port)) {
      if (_server == nullptr) {
        throw std::runtime_error("mini-carla in-process: no server for " + host + ":" + std::to_string(port));
      }
    }

    void set_timeout(int64_t value) {
      _timeout = value;
    }

    nonstd::optional<int64_t> get_timeout() const {
      return _timeout;
    }

    template <typename... Args>
    auto call(const std::string &function, Args &&... args) {
      return Invoke(function, Metadata::MakeSync(), std::forward<Args>(args)...);
    }

    /// As rpclib's async_call: a request whose response nobody reads.
    template <typename... Args>
    void async_call(const std::string &function, Args &&... args) {
      Invoke(function, Metadata::MakeAsync(), std::forward<Args>(args)...);
    }

  private:

    // rpclib's client::call encoding: [0 (call), msgid, name, [args...]].
    template <typename... Args>
    clmdep_msgpack::object_handle Invoke(const std::string &function, Args &&... args) {
      auto args_obj = std::make_tuple(args...);
      const int idx = _next_id++;
      auto call_obj = std::make_tuple(static_cast<uint8_t>(0), idx, function, args_obj);
      clmdep_msgpack::sbuffer buffer;
      clmdep_msgpack::pack(buffer, call_obj);
      std::string response = inproc::Call(_server.get(), buffer.data(), buffer.size());
      // [1 (response), msgid, error, result]
      auto handle = clmdep_msgpack::unpack(response.data(), response.size());
      auto &arr = handle.get().via.array;
      if (handle.get().type != clmdep_msgpack::type::ARRAY || arr.size != 4u) {
        throw std::runtime_error("mini-carla in-process: malformed response to " + function);
      }
      auto zone = std::move(handle.zone());
      if (arr.ptr[2].type != clmdep_msgpack::type::NIL) {
        auto error = std::make_shared<clmdep_msgpack::object_handle>(
            clmdep_msgpack::clone(arr.ptr[2]));
        throw ::rpc::rpc_error("rpc::rpc_error during call", function, error);
      }
      return clmdep_msgpack::object_handle(arr.ptr[3], std::move(zone));
    }

    inproc::ServerRef _server;
    int64_t _timeout = 5000;
    int _next_id = 0;
  };

} // namespace rpc
} // namespace carla
