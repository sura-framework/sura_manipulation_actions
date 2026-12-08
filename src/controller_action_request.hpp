#pragma once

#include <atomic>
#include <chrono>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <rclcpp_action/rclcpp_action.hpp>

namespace sura_manipulation_actions
{
template<class ActionT, class Deadline>
bool controllerRequest(const typename rclcpp_action::Client<ActionT>::SharedPtr & client,
  const typename ActionT::Goal & goal, const Deadline & deadline, const std::function<bool()> & canceled,
  typename rclcpp_action::ClientGoalHandle<ActionT>::WrappedResult & wrapped, std::string & error,
  const std::shared_ptr<std::atomic_bool> & in_flight = {})
{
  if (canceled() || std::chrono::steady_clock::now() >= deadline) {
    error = "Controller action request canceled or timed out; feasibility unknown";
    return false;
  }
  if (in_flight && !client->action_server_is_ready()) {
    error = "Controller action server is unavailable";
    return false;
  }
  if (in_flight && in_flight->exchange(true)) {
    error = "Previous controller action still awaiting a terminal response";
    return false;
  }
  // Handle late acceptance too, including cancellation while send_goal is in flight.
  struct Dispatch {std::mutex mutex; bool canceled = false; typename rclcpp_action::ClientGoalHandle<ActionT>::SharedPtr handle;};
  auto dispatch = std::make_shared<Dispatch>();
  typename rclcpp_action::Client<ActionT>::SendGoalOptions options;
  options.goal_response_callback =
    [dispatch, weak_client = std::weak_ptr(client), in_flight](
      typename rclcpp_action::ClientGoalHandle<ActionT>::SharedPtr handle) {
      if (!handle) {
        if (in_flight) {in_flight->store(false);}
        return;
      }
      bool cancel = false;
      {std::scoped_lock lock(dispatch->mutex); dispatch->handle = handle; cancel = dispatch->canceled;}
      if (auto client = weak_client.lock(); cancel && client) {
        try {client->async_cancel_goal(handle);} catch (const std::exception &) {}
      }
    };
  using Result = typename rclcpp_action::ClientGoalHandle<ActionT>::WrappedResult;
  std::shared_future<Result> terminal_response;
  if (in_flight) {
    // A cancel response can acknowledge the request while the goal is still running.
    auto completion = std::make_shared<std::promise<Result>>();
    terminal_response = completion->get_future().share();
    options.result_callback = [in_flight, completion](const Result & result) {
        in_flight->store(false);
        completion->set_value(result);
      };
  }
  const auto cancel_check = [&]() {
      typename rclcpp_action::ClientGoalHandle<ActionT>::SharedPtr handle;
      {std::scoped_lock lock(dispatch->mutex); dispatch->canceled = true; handle = dispatch->handle;}
      if (handle) {try {client->async_cancel_goal(handle);} catch (const std::exception &) {}}
    };
  bool sent = false;
  try {
    auto accepted = client->async_send_goal(goal, options);
    sent = true;
    while (accepted.wait_for(std::chrono::milliseconds(10)) != std::future_status::ready) {
      if (canceled() || std::chrono::steady_clock::now() >= deadline) {
        cancel_check(); error = "Controller action request canceled or timed out; feasibility unknown"; return false;
      }
    }
    const auto handle = accepted.get();
    if (!handle) {error = "Controller action request rejected: controller may be busy"; return false;}
    auto result = in_flight ? terminal_response : client->async_get_result(handle);
    while (result.wait_for(std::chrono::milliseconds(10)) != std::future_status::ready) {
      if (canceled() || std::chrono::steady_clock::now() >= deadline) {
        cancel_check(); error = "Controller action canceled or timed out; feasibility unknown"; return false;
      }
    }
    wrapped = result.get();
    return true;
  } catch (const std::exception & e) {
    if (!sent && in_flight) {in_flight->store(false);}
    cancel_check(); error = e.what(); return false;
  }
}

}  // namespace sura_manipulation_actions
