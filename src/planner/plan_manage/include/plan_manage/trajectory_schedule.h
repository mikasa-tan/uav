#ifndef EGO_TRAJECTORY_SCHEDULE_H
#define EGO_TRAJECTORY_SCHEDULE_H

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <map>
#include <set>
#include <string>
#include <utility>

namespace ego_planner
{
// Payload stays attached to its original absolute clock; this class never retimes it.
//
// Execution permits are 0.1 s leases over a fixed-period slot chain.  A new
// curve is only continuous when its start equals the previous slot end.  The
// historical strict rule rejected any curve whose start was already in the
// past, which made a late planner release skip the boundary and leave a gap.
// Here a curve is accepted late only if it is exactly the next slot of the
// chain and within max_activation_lateness; arbitrary late curves are still
// rejected and their timestamps are never rewritten.
template <class Payload> class TrajectorySchedule
{
public:
  struct Entry
  {
    int64_t id;
    double start, end;
    Payload payload;
  };

  bool strict = false;
  bool require_permit = false;
  double max_activation_lateness = 0.05;
  double max_start_lead = 1.0;
  double slot_period = 0.1;
  std::unique_ptr<Entry> active, pending;

  bool clock(double now)
  {
    const bool reset = last_now_ >= 0.0 && now < last_now_;
    if (reset)
    {
      active.reset(); pending.reset();
      if (!permits_.empty()) last_id_ = std::max(last_id_, permits_.rbegin()->first);
      permits_.clear();
      // Keep the ID watermark: delayed pre-reset messages must not revive old curves.
      last_start_ = -1.0;
      last_slot_start_ = -1.0;
      active_slot_start_ = -1.0;
    }
    last_now_ = now;
    return reset;
  }

  // A tombstone may be reclaimed only once the global floor covers it.
  void cancelCandidate(int64_t id)
  {
    if (id < first_allowed_id_) return;
    cancelled_.insert(id);
    permits_.erase(id);
    if (pending && pending->id == id) pending.reset();
    if (active && active->id == id) active.reset();
  }

  double pendingSlotStart() const { return pending ? pending->start : -1.; }

  void cancelBefore(int64_t first_allowed_id)
  {
    if (first_allowed_id <= first_allowed_id_) return;
    first_allowed_id_ = first_allowed_id;
    cancelled_.erase(cancelled_.begin(), cancelled_.lower_bound(first_allowed_id_));
    if (active && active->id < first_allowed_id_) active.reset();
    if (pending && pending->id < first_allowed_id_) pending.reset();
    for (auto it=permits_.begin();it!=permits_.end();)
      if (it->first<first_allowed_id_) it=permits_.erase(it); else ++it;
    if (!active && !pending && first_allowed_id_ > last_id_)
    {
      last_slot_start_ = -1.0;
      active_slot_start_ = -1.0;
    }
  }

  std::string permit(int64_t id, uint64_t epoch, double start, double end, double until, double now)
  {
    if (clock(now)) return "clock_reset";
    if (id<first_allowed_id_ || cancelled_.count(id) || epoch<epoch_ ||
        (id<=last_id_ && (!active || active->id!=id) && (!pending || pending->id!=id))) return "revoked_permit";
    if (!std::isfinite(start) || !std::isfinite(end) || !std::isfinite(until) ||
        start<=0 || end<=start || until<=now || until<=start || until>end || until>start+.100001)
      return "invalid_permit_time";
    if (epoch>epoch_) {
      if ((active && id<=active->id) || permits_.count(id)) return "revoked_permit";
      permits_.clear();
      cancelBefore(id);
      epoch_=epoch;
    }
    auto previous=permits_.find(id);
    if (previous!=permits_.end() && (previous->second.start!=start || previous->second.end!=end || previous->second.until!=until))
      return "contradictory_permit";
    permits_[id]={start,end,until};
    while (permits_.size()>32) permits_.erase(permits_.begin());
    return "permit_received";
  }

  double activeUntil() const {
    if(!active)return 0.;
    auto it=permits_.find(active->id);
    return require_permit ? (it==permits_.end()?0.:it->second.until) : active->end;
  }

  bool permitted(const Entry &entry, double now) const
  {
    if (!require_permit) return true;
    auto it=permits_.find(entry.id);
    return it!=permits_.end() && now>=it->second.start && std::abs(it->second.start-entry.start)<1e-6 &&
      std::abs(it->second.end-entry.end)<1e-6 && now<it->second.until;
  }

  bool continuousWithChain(double start) const
  {
    const double period = slot_period > 0 ? slot_period : .1;
    if (last_slot_start_ >= 0 && std::abs(start-(last_slot_start_+period))<1e-6) return true;
    if (active_slot_start_ >= 0 && std::abs(start-(active_slot_start_+period))<1e-6) return true;
    return false;
  }

  std::string submit(Entry entry, double now)
  {
    clock(now);
    if (!std::isfinite(now) || now <= 0 || !std::isfinite(entry.start) ||
        !std::isfinite(entry.end) || entry.start <= 0 || entry.end <= entry.start || entry.id < 0)
      return "invalid_time_or_id";
    if (entry.id < first_allowed_id_ || cancelled_.count(entry.id)) return "revoked_id";
    if (entry.id <= last_id_) return "duplicate_or_out_of_order_id";
    if (entry.start < last_start_) return "out_of_order_start";
    if (now >= entry.end) return "expired_on_arrival";
    last_submit_continuous_ = continuousWithChain(entry.start);
    if (strict)
    {
      if (require_permit && last_slot_start_ >= 0 && !last_submit_continuous_)
        return "non_continuous_slot";
      if (now >= entry.start)
      {
        if (!last_submit_continuous_ || now-entry.start > max_activation_lateness + 1e-9)
          return "late_on_arrival";
      }
      if (entry.start-now > max_start_lead) return "start_too_far_ahead";
    }
    if (require_permit && pending)
    {
      // A newer same-slot replacement can beat the cancellation over ROS.
      if (permits_.count(pending->id)) return "authorized_slot_pending";
      if (std::abs(pending->start-entry.start)>=1e-6) return "non_continuous_slot";
    }
    last_id_ = entry.id;
    last_start_ = entry.start;
    if (!require_permit) last_slot_start_ = entry.start;
    pending.reset(new Entry(std::move(entry)));
    return "queued";
  }

  std::string advance(double now)
  {
    if (!std::isfinite(now) || now <= 0)
    {
      active.reset(); pending.reset();
      return "invalid_clock";
    }
    if (clock(now)) return "clock_reset";
    std::string event;
    if (pending && now >= pending->start)
    {
      if (now >= pending->end || (strict && now-pending->start > max_activation_lateness + 1e-9))
      {
        pending.reset(); event = "activation_deadline_missed";
      }
      else if (permitted(*pending,now))
      {
        active_slot_start_ = pending->start;
        last_slot_start_ = pending->start;
        active = std::move(pending); event = "activated";
      }
    }
    if (active && !permitted(*active,now))
    {
      active.reset();if(event.empty())event="execution_permit_expired";
    }
    if (strict && active && now >= active->end)
    {
      active.reset(); if (event.empty()) event = "active_expired";
    }
    return event;
  }

  double lastSlotStart() const { return last_slot_start_; }
  double activeSlotStart() const { return active_slot_start_; }
  bool lastSubmitContinuous() const { return last_submit_continuous_; }

private:
  struct Permit { double start,end,until; };
  std::map<int64_t,Permit> permits_;
  std::set<int64_t> cancelled_;
  uint64_t epoch_=0;
  int64_t last_id_ = -1, first_allowed_id_ = 0;
  double last_now_ = -1.0, last_start_ = -1.0;
  double last_slot_start_ = -1.0, active_slot_start_ = -1.0;
  bool last_submit_continuous_ = false;
};
}  // namespace ego_planner
#endif
