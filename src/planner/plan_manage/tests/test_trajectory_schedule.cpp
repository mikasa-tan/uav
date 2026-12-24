#include "plan_manage/trajectory_schedule.h"
#include <cstdlib>
#include <iostream>
#include <limits>

using Schedule = ego_planner::TrajectorySchedule<int>;
#define CHECK(x) do { ++checks; if (!(x)) { std::cerr << "line " << __LINE__ << ": " << #x << "\n"; return 1; } } while (false)

int main()
{
  int checks = 0;
  Schedule s; s.strict = true;
  CHECK(s.submit({0,10.2,11.2,42},10.)=="queued");
  CHECK(s.advance(10.1).empty() && !s.active && s.pending);
  CHECK(s.advance(10.2)=="activated" && s.active->payload==42);
  CHECK(s.submit({1,10.6,11.6,43},10.3)=="queued");
  CHECK(s.advance(10.5).empty() && s.active->id==0);
  CHECK(s.submit({1,10.6,11.6,99},10.51)=="duplicate_or_out_of_order_id");
  CHECK(s.submit({0,10.7,11.7,99},10.52)=="duplicate_or_out_of_order_id");
  CHECK(s.submit({2,10.55,11.55,99},10.53)=="out_of_order_start");
  CHECK(s.advance(10.61)=="activated" && s.active->payload==43);
  CHECK(s.active->start==10.6);  // Same absolute clock, including normal callback lateness.
  CHECK(s.submit({2,10.62,11.62,99},10.63)=="late_on_arrival");
  CHECK(s.submit({2,10.8,10.9,99},11.)=="expired_on_arrival");
  CHECK(s.submit({2,13.,14.,99},11.01)=="start_too_far_ahead");
  CHECK(s.submit({2,11.1,12.1,44},11.02)=="queued");
  CHECK(s.advance(11.16)=="activation_deadline_missed" && s.active->id==1 && !s.pending);
  CHECK(s.advance(11.6)=="active_expired" && !s.active);
  CHECK(s.submit({3,11.8,12.8,45},11.7)=="queued");
  s.cancelBefore(4);
  CHECK(!s.active && !s.pending);
  CHECK(s.submit({3,11.9,12.9,45},11.71)=="revoked_id");
  CHECK(s.submit({4,12.,13.,46},11.8)=="queued");
  s.cancelBefore(4);  // Reordered cancellation must not revoke a newer session's candidate.
  CHECK(s.pending && s.pending->id==4);
  CHECK(s.advance(12.)=="activated");
  CHECK(s.advance(2.)=="clock_reset" && !s.active && !s.pending);
  CHECK(s.submit({4,2.2,3.2,46},2.01)=="duplicate_or_out_of_order_id");
  CHECK(s.submit({5,2.2,3.2,47},2.02)=="queued");
  CHECK(s.advance(2.2)=="activated");
  s.cancelBefore(6); CHECK(!s.active);
  CHECK(s.submit({6,2.3,2.3,1},2.21)=="invalid_time_or_id");
  CHECK(s.submit({6,std::numeric_limits<double>::quiet_NaN(),3.,1},2.22)=="invalid_time_or_id");
  Schedule legacy;
  CHECK(legacy.submit({1,10.,11.,7},10.1)=="queued");
  CHECK(legacy.advance(10.11)=="activated");
  CHECK(legacy.advance(11.2).empty() && legacy.active); // Existing static endpoint hold.
  CHECK(legacy.submit({2,11.5,12.5,8},11.3)=="queued");
  CHECK(legacy.advance(11.4).empty() && legacy.active->payload==7);
  CHECK(legacy.advance(11.5)=="activated" && legacy.active->payload==8);
  Schedule leased;leased.strict=true;leased.require_permit=true;
  CHECK(leased.submit({0,20.1,23.1,1},20.)=="queued");
  CHECK(leased.advance(20.1).empty() && !leased.active);
  CHECK(leased.permit(0,1,20.1,23.1,20.2,20.1)=="permit_received");
  CHECK(leased.advance(20.11)=="activated");
  CHECK(leased.permit(0,1,20.1,23.1,20.19,20.11)=="contradictory_permit");
  CHECK(leased.submit({1,20.2,23.2,2},20.12)=="queued");
  CHECK(leased.permit(1,1,20.2,23.2,20.3,20.13)=="permit_received");
  CHECK(leased.advance(20.19).empty() && leased.active->id==0);
  CHECK(leased.advance(20.2)=="activated" && leased.active->id==1);
  CHECK(leased.advance(20.3)=="execution_permit_expired" && !leased.active);
  CHECK(leased.permit(2,1,20.4,23.4,23.4,20.3)=="invalid_permit_time");
  leased.cancelBefore(3);
  CHECK(leased.permit(2,1,20.4,23.4,20.5,20.3)=="revoked_permit");
  // Continuous fixed-period chain: a late release is accepted only at the
  // exact previous slot end, and never retimed to now+lead.
  Schedule chain;chain.strict=true;chain.max_activation_lateness=.05;
  CHECK(chain.submit({0,30.1,33.1,1},30.)=="queued");
  CHECK(chain.advance(30.1)=="activated" && chain.active->id==0);
  CHECK(chain.submit({2,30.2,33.2,3},30.25)=="queued");        // 50 ms late, continuous
  CHECK(chain.lastSubmitContinuous());
  CHECK(chain.advance(30.25)=="activated" && chain.active->id==2);
  CHECK(chain.activeSlotStart()==30.2 && chain.lastSlotStart()==30.2);
  CHECK(chain.submit({3,30.3,33.3,4},30.27)=="queued");
  CHECK(chain.advance(30.31)=="activated" && chain.active->id==3);
  CHECK(chain.submit({4,30.35,33.35,5},30.38)=="late_on_arrival"); // 30.35 != 30.3+0.1
  CHECK(chain.submit({5,30.5,33.5,6},30.55)=="late_on_arrival");   // 300 ms later, gap
  // A continuous lease handover activates exactly at the slot boundary; an
  // ungranted continuous candidate never activates early.
  Schedule handover;handover.strict=true;handover.require_permit=true;
  CHECK(handover.submit({0,40.1,43.1,1},40.0)=="queued");
  CHECK(handover.permit(0,1,40.1,43.1,40.2,40.05)=="permit_received");
  CHECK(handover.advance(40.1)=="activated" && handover.active->id==0);
  CHECK(handover.submit({1,40.2,43.2,2},40.15)=="queued");
  CHECK(handover.advance(40.15).empty() && handover.active->id==0);
  CHECK(handover.permit(1,1,40.2,43.2,40.3,40.16)=="permit_received");
  CHECK(handover.advance(40.2)=="activated" && handover.active->id==1);
  CHECK(handover.submit({2,40.4,43.4,3},40.25)=="non_continuous_slot");
  CHECK(handover.submit({2,40.3,43.3,3},40.25)=="queued");
  CHECK(handover.permit(2,1,40.3,43.3,40.4,40.26)=="permit_received");
  CHECK(handover.advance(40.3)=="activated" && handover.active->id==2);
  CHECK(handover.advance(40.41)=="execution_permit_expired" && !handover.active);
  // T2_run03: /clock stops 3 ms into a queued slot, before the next command
  // timer sample. Independent status polling must select the due lease once,
  // never move its timestamp, and must not renew it during a paused clock.
  Schedule paused;paused.strict=true;paused.require_permit=true;
  CHECK(paused.submit({55,73.3,76.3,55},73.21)=="queued");
  CHECK(paused.permit(55,1,73.3,76.3,73.4,73.22)=="permit_received");
  CHECK(paused.advance(73.3)=="activated");
  CHECK(paused.submit({56,73.4,76.4,56},73.315)=="queued");
  CHECK(paused.permit(56,1,73.4,76.4,73.5,73.316)=="permit_received");
  CHECK(paused.advance(73.399).empty() && paused.active->id==55);
  CHECK(paused.advance(73.403)=="activated" && paused.active->id==56);
  CHECK(paused.active->start==73.4 && paused.activeUntil()==73.5);
  CHECK(paused.advance(73.403).empty() && paused.active->id==56);
  CHECK(paused.advance(73.5)=="execution_permit_expired" && !paused.active);
  Schedule missing;missing.strict=true;missing.require_permit=true;
  CHECK(missing.submit({1,80.1,83.1,1},80.)=="queued");
  CHECK(missing.advance(80.103).empty() && !missing.active);
  missing.cancelBefore(2);
  CHECK(missing.advance(80.104).empty() && !missing.active && !missing.pending);
  CHECK(paused.advance(1.)=="clock_reset" && !paused.active && !paused.pending);
  for(bool first:{true,false}) for(bool cancel_first:{true,false}) for(bool permit_first:{true,false})
  {
    Schedule tx; tx.strict=tx.require_permit=true;
    if(!first) {
      CHECK(tx.submit({139,78.,81.,0},77.95)=="queued");
      CHECK(tx.permit(139,1,78.,81.,78.1,77.96)=="permit_received");
      CHECK(tx.advance(78.003)=="activated");
    }
    if(!cancel_first) {
      CHECK(tx.submit({140,78.1,81.1,1},78.009)=="queued");
      CHECK(tx.lastSlotStart()==(first?-1.:78.));
      CHECK(tx.submit({142,78.2,81.2,1},78.011)=="non_continuous_slot");
    }
    tx.cancelCandidate(140);tx.cancelCandidate(140);
    CHECK(!tx.pending && (first?!tx.active:(tx.active->id==139 && tx.activeUntil()==78.1)));
    CHECK(tx.submit({140,78.1,81.1,1},78.012)=="revoked_id");
    CHECK(tx.permit(140,1,78.1,81.1,78.2,78.012)=="revoked_permit");
    if(permit_first) CHECK(tx.permit(141,1,78.1,81.1,78.2,78.013)=="permit_received");
    CHECK(tx.submit({141,78.1,81.1,2},78.014)=="queued");
    CHECK(tx.submit({141,78.1,81.1,2},78.015)=="duplicate_or_out_of_order_id");
    CHECK(tx.permit(141,1,78.1,81.1,78.2,78.016)=="permit_received");
    CHECK(tx.submit({142,78.1,81.1,3},78.017)=="authorized_slot_pending");
    tx.cancelCandidate(140);
    CHECK(tx.advance(78.1)=="activated" && tx.active->id==141 && tx.active->start==78.1);
    CHECK(tx.advance(78.2)=="execution_permit_expired" && !tx.active);
    tx.cancelBefore(143);tx.cancelBefore(1);
    CHECK(tx.submit({140,78.3,81.3,4},78.21)=="revoked_id");
    CHECK(tx.permit(143,0,78.3,81.3,78.4,78.21)=="revoked_permit");
  }
  Schedule reorder;reorder.strict=reorder.require_permit=true;
  CHECK(reorder.submit({1,5.1,8.1,0},5.)=="queued");
  CHECK(reorder.submit({2,5.1,8.1,0},5.)=="queued");
  reorder.cancelCandidate(1);
  CHECK(reorder.permit(2,2,5.1,8.1,5.2,5.)=="permit_received");
  CHECK(reorder.advance(5.1)=="activated" && reorder.active->id==2);
  reorder.cancelBefore(3);
  CHECK(!reorder.active);
  CHECK(reorder.permit(4,2,5.2,8.2,5.3,5.11)=="permit_received");
  CHECK(reorder.advance(1.)=="clock_reset");
  CHECK(reorder.submit({4,1.1,4.1,4},1.)=="duplicate_or_out_of_order_id");
  std::cout << "trajectory_schedule: " << checks << " checks passed\n";
  return 0;
}
