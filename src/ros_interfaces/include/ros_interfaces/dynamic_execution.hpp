#pragma once
#include <cmath>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <utility>

namespace ros_interfaces {
// One planner/controller pair per executor node. A permit never crosses node
// or ROS context boundaries, even with multiple executors in one process.
class DynamicExecution
{
public:
  struct Feedback
  {
    double stamp{}, progress{}, vx{}, vy{};
  };
  using Check = std::function<bool(const Feedback &)>;
  template <class Node>
  static std::shared_ptr<DynamicExecution> forNode(const std::shared_ptr<Node> & node, bool create)
  {
    auto base = node->get_node_base_interface();
    auto registry = base->get_context()->template get_sub_context<Registry>();
    std::lock_guard<std::mutex> lock(registry->mutex);
    for (auto i = registry->entries.begin(); i != registry->entries.end();) {
      if (i->second.expired())
        i = registry->entries.erase(i);
      else
        ++i;
    }
    auto & slot = registry->entries[base.get()];
    auto result = slot.lock();
    if (create && !result) {
      result = std::make_shared<DynamicExecution>();
      slot = result;
    }
    return result;
  }

  bool grant(uint32_t id, double reference, double now, double until, Check check)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    // IDs advance across goals and revocations. Use serial arithmetic so
    // wraparound does not authorize a delayed grant for the previous ID.
    if (!check || !std::isfinite(reference) || !std::isfinite(now) || !std::isfinite(until) ||
        reference > now || now >= until ||
        (initialized_ && (id - id_ >= (1u << 31) || (id == id_ && reference != reference_))))
      return false;
    initialized_ = true;
    // A timer already checking the old trajectory may finish after a stop.
    // Only a new committed reference can leave the revoked/expired state.
    if (id == id_ && reference == reference_ && (denied_ || now < issued_ || now >= until_)) {
      denied_ = true;
      return false;
    }
    if (id != id_ || reference != reference_) {
      progress_ = {};
      denied_ = false;
    }
    id_ = id;
    reference_ = reference;
    issued_ = now;
    until_ = until;
    check_ = std::move(check);
    return true;
  }
  bool denied() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return denied_;
  }
  void revoke()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    denied_ = true;
    check_ = {};
    progress_ = {};
  }
  Feedback progress(uint32_t id) const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return id == id_ ? progress_ : Feedback{};
  }

  // Serialize the last check AND publication with revocation. check must be
  // bounded and use only immutable data, never a planner/map mutex.
  template <class Publish>
  void publish(
    uint32_t id, double reference, double now, double offset, double vx, double vy, Publish publishCommand)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const Feedback command{now, offset, vx, vy};
    bool ok = !denied_ && check_ && id_ == id && reference == reference_ && now >= issued_ &&
              now < until_ && std::isfinite(offset) && offset >= 0 && std::isfinite(vx) &&
              std::isfinite(vy) && check_(command);
    if (ok)
      progress_ = command;
    else if (check_ && id == id_ && reference == reference_)
      denied_ = true;
    publishCommand(ok);
  }

private:
  struct Registry
  {
    std::mutex mutex;
    std::map<const void *, std::weak_ptr<DynamicExecution>> entries;
  };
  mutable std::mutex mutex_;
  uint32_t id_{};
  double reference_{}, issued_{}, until_{};
  Check check_;
  bool initialized_{false}, denied_{false};
  Feedback progress_{};
};
}  // namespace ros_interfaces
