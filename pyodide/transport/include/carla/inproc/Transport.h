// typesafe_carla's in-process transport: LibCarla's client talking to a
// mini-carla server linked into the same (WebAssembly) module.
//
// LibCarla's carla::rpc::Client (rpclib) and carla::streaming::Client (asio
// TCP) are replaced by the two headers next to this one, which shadow
// LibCarla's on the include path; nothing else in LibCarla changes. The
// bytes crossing the seam are the wire protocol's: each RPC is the
// msgpack-rpc request rpclib would have written to the socket, answered by
// the same mini_carla::rpc::dispatch the TCP server runs, and each stream
// message is the payload LibCarla's streaming client would have read.
//
// There are no threads: a stream message the server publishes during a call
// is queued and delivered (the subscriber's callback runs) when the call
// returns, before its result reaches LibCarla -- as if the message had
// arrived on its stream thread just before the response. So after
// `tick_cue` returns, the episode already has the frame's snapshot.
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>

namespace carla {
class Buffer;
namespace inproc {

  /// A server reference: it keeps the server's world alive until the last
  /// copy is destroyed (mini-carla's `mc_inproc_server_release`), so a world
  /// `mc_inproc_stop` forgot is freed with its last client. Null for none.
  using ServerRef = std::shared_ptr<const void>;

  /// The in-process server a client of `host:port` reaches (mini-carla's
  /// `mc_inproc_server`: made with the default world on first use).
  ServerRef Server(const std::string &host, uint16_t port);

  /// The server whose streams have `stream_port` (a stream token's port).
  ServerRef ServerForStream(uint16_t stream_port);

  /// Sends one encoded msgpack-rpc message. Returns the encoded response
  /// (empty for a notification). Delivers queued stream messages before it
  /// returns. Throws std::runtime_error if the server rejects the message.
  std::string Call(const void *server, const char *data, size_t size);

  using StreamCallback = std::function<void(Buffer)>;

  /// Subscribes `callback` to `stream_id`; returns the key to unsubscribe.
  uint64_t Subscribe(const void *server, uint32_t stream_id, StreamCallback callback);
  void Unsubscribe(const void *server, uint32_t stream_id, uint64_t key);

  /// What `Simulator::WaitForTick` does in place of blocking, with no other
  /// thread to deliver a tick: the server of `endpoint` (a client's
  /// "host:port") ticks once if its world is asynchronous, and the frame is
  /// delivered before this returns true. False for a synchronous world: only
  /// a client's tick advances it, and no other client can run while this
  /// one waits, so the wait could only time out.
  bool AwaitTick(const std::string &endpoint);

  /// Runs the callbacks of the stream messages queued so far (re-entrant
  /// calls return at once; the outermost one drains the queue).
  void Deliver();

} // namespace inproc
} // namespace carla
