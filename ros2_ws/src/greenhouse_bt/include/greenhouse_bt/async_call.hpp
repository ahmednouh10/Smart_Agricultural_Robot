// AsyncCall<Srv>: one non-blocking service call at a time. The tick thread never waits on a future (skill rule "callback waits"):
// it sends, then polls done() on later ticks. The reply is stored by an executor-thread callback into a shared state, so a
// late reply after the owner node was halted or destroyed is harmless.
#pragma once
#include <memory>
#include <mutex>

#include "rclcpp/rclcpp.hpp"

namespace greenhouse_bt
{

template<class Srv>
class AsyncCall
{
public:
  using Request = typename Srv::Request;
  using Response = typename Srv::Response;
  using Client = rclcpp::Client<Srv>;

  explicit AsyncCall(typename Client::SharedPtr client)
  : client_(std::move(client)), st_(std::make_shared<State>()) {}

  AsyncCall(AsyncCall && o) noexcept : client_(std::move(o.client_)), st_(std::move(o.st_)) {}
  AsyncCall(const AsyncCall &) = delete;
  AsyncCall & operator=(const AsyncCall &) = delete;

  bool serviceReady() const {return client_->service_is_ready();}

  // Start a call. Any earlier call is forgotten (its reply is ignored).
  void send(std::shared_ptr<Request> req)
  {
    auto st = std::make_shared<State>();
    st->pending = true;
    {
      std::lock_guard<std::mutex> lk(m_);
      st_ = st;
    }
    client_->async_send_request(
      req, [st](typename Client::SharedFuture f) {
        std::lock_guard<std::mutex> lk(st->m);
        if (st->ignored) {return;}
        st->resp = f.get();
        st->pending = false;
        st->done = true;
      });
  }

  bool pending() const {auto s = state(); std::lock_guard<std::mutex> lk(s->m); return s->pending;}
  bool done() const {auto s = state(); std::lock_guard<std::mutex> lk(s->m); return s->done;}
  std::shared_ptr<Response> response() const {auto s = state(); std::lock_guard<std::mutex> lk(s->m); return s->resp;}

  // Drop the call: the reply (if it ever comes) is ignored. Non-blocking.
  void forget()
  {
    auto s = state();
    std::lock_guard<std::mutex> lk(s->m);
    s->ignored = true;
    s->pending = false;
  }

private:
  struct State
  {
    std::mutex m;
    bool pending = false;
    bool done = false;
    bool ignored = false;
    std::shared_ptr<Response> resp;
  };
  std::shared_ptr<State> state() const {std::lock_guard<std::mutex> lk(m_); return st_;}

  typename Client::SharedPtr client_;
  mutable std::mutex m_;
  std::shared_ptr<State> st_;
};

}  // namespace greenhouse_bt
