#pragma once

#include <chrono>
#include <functional>
#include <mutex>
#include <rclcpp_action/rclcpp_action.hpp>

namespace sura_manipulation_actions
{
template<class ActionT, class Deadline>
bool controllerRequest(const typename rclcpp_action::Client<ActionT>::SharedPtr & client,
  const typename ActionT::Goal & goal, const Deadline & deadline, const std::function<bool()> & canceled,
  typename rclcpp_action::ClientGoalHandle<ActionT>::WrappedResult & wrapped, std::string & error)
{
  // Handle late acceptance too, including cancellation while send_goal is in flight.
  struct Dispatch {std::mutex mutex; bool canceled = false; typename rclcpp_action::ClientGoalHandle<ActionT>::SharedPtr handle;};
  auto dispatch = std::make_shared<Dispatch>();
  typename rclcpp_action::Client<ActionT>::SendGoalOptions options;
  options.goal_response_callback = [dispatch, client](typename rclcpp_action::ClientGoalHandle<ActionT>::SharedPtr handle) {
      bool cancel = false;
      {std::scoped_lock lock(dispatch->mutex); dispatch->handle = handle; cancel = dispatch->canceled;}
      if (cancel && handle) {try {client->async_cancel_goal(handle);} catch (const std::exception &) {}}
    };
  const auto cancel_check = [&]() {
      typename rclcpp_action::ClientGoalHandle<ActionT>::SharedPtr handle;
      {std::scoped_lock lock(dispatch->mutex); dispatch->canceled = true; handle = dispatch->handle;}
      if (handle) {try {client->async_cancel_goal(handle);} catch (const std::exception &) {}}
    };
  try {
    auto accepted = client->async_send_goal(goal, options);
    while (accepted.wait_for(std::chrono::milliseconds(10)) != std::future_status::ready) {
      if (canceled() || std::chrono::steady_clock::now() >= deadline) {
        cancel_check(); error = "Controller action request canceled or timed out; feasibility unknown"; return false;
      }
    }
    const auto handle = accepted.get();
    if (!handle) {error = "Controller action request rejected: controller may be busy"; return false;}
    auto result = client->async_get_result(handle);
    while (result.wait_for(std::chrono::milliseconds(10)) != std::future_status::ready) {
      if (canceled() || std::chrono::steady_clock::now() >= deadline) {
        cancel_check(); error = "Controller action canceled or timed out; feasibility unknown"; return false;
      }
    }
    wrapped = result.get();
    return true;
  } catch (const std::exception & e) {
    cancel_check(); error = e.what(); return false;
  }
}

}  // namespace sura_manipulation_actions
