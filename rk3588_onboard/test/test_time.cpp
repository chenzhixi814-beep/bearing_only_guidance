#include "rk3588_onboard/time_match.hpp"
#include "rk3588_onboard/odometry.h"
#include <stdexcept>
#include <iostream>
static void check(bool v){if(!v)throw std::runtime_error("time contract failed");}
using J=bog::runtime::Json;
static J sync(bool valid=true,unsigned epoch=0){return {{"type","sync"},{"received_ns",10000000000LL},{"sync_valid",valid},{"accepted",true},{"epoch",epoch}};}
static J sample(long long t,unsigned epoch=0){return {{"type","odometry"},{"received_ns",t+1000000},{"sample_ns",t},{"sync_valid",true},{"epoch",epoch},{"reason","ready"},{"q",{1,0,0,0}},{"velocity",{2,0,0}}};}
int main(){
 for(long long offset:{-500000000LL,500000000LL}){
  onboard_timesync s{};
  for(int i=1;i<=5;i++){s.pending=i*1000000000LL;check(onboard_sync_reply(&s,s.pending+500000+offset,s.pending,s.pending+1000000));}
  check(onboard_sync_valid(&s,5001000000LL));check(s.offset==offset);
  int64_t mapped=0;check(onboard_sync_map(&s,(5000000000LL+offset)/1000,5001000000LL,&mapped));check(mapped==5000000000LL);
  check(!onboard_sync_map(&s,UINT64_MAX,5001000000LL,&mapped));
  check(!onboard_sync_valid(&s,9000000000LL));
  s.pending=6000000000LL;check(!onboard_sync_reply(&s,6000000000LL,s.pending+1,6001000000LL));
  check(!onboard_sync_reply(&s,6000000000LL,s.pending,6030000000LL));check(!s.samples);
 }
 // 1500 ppm 的连续漂移不能被误当成反复跳钟；映射误差应保持在 1 ms 内。
 onboard_timesync drifting{};
 for(int i=1;i<=60;i++){
  auto t=i*1000000000LL;auto offset=-8000000000LL+i*1500000LL;
  if(t+offset<=0)continue;
  drifting.pending=t;
  check(onboard_sync_reply(&drifting,t+500000+offset,t,t+1000000));
  if(drifting.samples>=5){int64_t x=0;check(onboard_sync_map(&drifting,(t+offset)/1000,t+1000000,&x));check(std::llabs(x-t)<1000000);}
 }
 check(drifting.epoch==0 && drifting.samples>40);
 onboard_timesync extreme{};
 for(int i=1;i<=5;i++){extreme.pending=i*1000000000LL;check(onboard_sync_reply(&extreme,INT64_MAX-10000000000LL+extreme.pending,extreme.pending,extreme.pending+1000000));}
 onboard::TimeMatcher m;check(m.match(10000000000LL,10000000000LL)["reason"]=="sync_invalid");
 m.ingest(sync());m.ingest(sample(10000000000LL));m.ingest(sample(10020000000LL));
 auto r=m.match(10010000000LL,10030000000LL);check(r["matched"]==true);check(r["velocity_sample_ns"]==10000000000LL);check(r["physical_control_tx"]==0);
 check(m.match(10030000000LL,10030000000LL)["reason"]=="waiting_right_sample");
 check(m.match(10010000000LL,10200000000LL)["reason"]=="observation_expired");
 m.ingest(sync(false,1));check(m.match(10010000000LL,10030000000LL)["reason"]=="sync_invalid");
 m.ingest(sync(true,1));check(m.match(10010000000LL,10030000000LL)["reason"]=="missing_left_sample");
 onboard_timesync s{};s.samples=5;s.last=10000000000LL;s.offset=500000000;
 mavlink_odometry_t v{};v.time_usec=10450000;v.frame_id=MAV_FRAME_LOCAL_NED;v.child_frame_id=MAV_FRAME_LOCAL_NED;v.q[0]=1;v.vx=2;
 mavlink_message_t msg{};mavlink_msg_odometry_encode(1,1,&msg,&v);onboard_odometry o{};
 // ODOMETRY always uses the PX4 sample timestamp contract.
 check(std::string(onboard_odometry_update(&o,&msg,&s,10000000000LL))=="ready");check(o.sample_ns==9950000000LL);
 check(std::string(onboard_odometry_update(&o,&msg,&s,10000000000LL))=="nonadvancing_sample");
 // 回归：同一time_usec遇到offset下调，映射值会前进，但仍必须拒绝。
 s.offset-=1000000;
 check(std::string(onboard_odometry_update(&o,&msg,&s,10001000000LL))=="nonadvancing_sample");
 check(!o.mapped&&o.last_mapped==9950000000LL);
 // 下一条真正的新观测应被接受；负漂移同样不能刷新重复观测。
 v.time_usec+=1000;mavlink_msg_odometry_encode(1,1,&msg,&v);
 check(std::string(onboard_odometry_update(&o,&msg,&s,10002000000LL))=="ready");
 s.drift_ppb=-1000000;
 check(std::string(onboard_odometry_update(&o,&msg,&s,10003000000LL))=="nonadvancing_sample");
 check(!o.mapped);
 v.reset_counter=1;mavlink_msg_odometry_encode(1,1,&msg,&v);check(std::string(onboard_odometry_update(&o,&msg,&s,10003000000LL))=="ready");check(s.samples==5&&s.epoch==1);
 v.time_usec=100;mavlink_msg_odometry_encode(1,1,&msg,&v);onboard_odometry_update(&o,&msg,&s,10000000000LL);check(s.samples==0&&s.epoch==2);
 // Removing the declaration does not allow future or expired samples.
 onboard_timesync timing{};timing.samples=5;timing.last=10000000000LL;
 for (const auto &invalid : {std::pair<uint64_t,const char*>{10001000,"future_sample"},
                             {9899000,"sample_expired"}}) {
  onboard_odometry candidate{};
  v.time_usec=invalid.first;mavlink_msg_odometry_encode(1,1,&msg,&v);
  check(std::string(onboard_odometry_update(&candidate,&msg,&timing,10000000000LL))==invalid.second);
  check(!candidate.mapped);
 }
 // 回归：2.9秒到达的请求/拒绝响应不能将3秒有效期延长到5.9秒。
 for(int packet=0;packet<3;packet++){
  onboard::TimeMatcher expiry;expiry.ingest(sync());
  J ignored=sync();ignored["received_ns"]=12900000000LL;
  if(packet==0)ignored["accepted"]=false; // PX4请求
  if(packet==1)ignored["accepted"]=false; // 拒绝或重复响应
  if(packet==2)ignored.erase("accepted"); // 缺少明确接受标志也不能续期
  expiry.ingest(ignored);
  expiry.ingest(sample(12980000000LL));expiry.ingest(sample(12990000000LL));
  check(expiry.match(12985000000LL,12999000000LL)["matched"]==true);
  check(expiry.match(12985000000LL,13000000000LL)["reason"]=="sync_invalid");
  check(expiry.match(12985000000LL,15000000000LL)["reason"]=="sync_invalid");
  J accepted=sync();accepted["received_ns"]=13000000000LL;expiry.ingest(accepted);
  check(expiry.match(12985000000LL,13000000000LL)["matched"]==true);
 }
 // 未曾接受响应时，不能因received_ns接近0而误认为仍在3秒窗口内。
 onboard::TimeMatcher never_synced;auto unaccepted=sync();unaccepted["received_ns"]=1000000;
 unaccepted["accepted"]=false;never_synced.ingest(unaccepted);
 check(never_synced.match(1000000,1000000)["reason"]=="sync_invalid");
 // 估计器新段不等于新时钟，必须继承原接受响应的到期时刻。
 onboard::TimeMatcher segment;segment.ingest(sync());segment.ingest(sample(12980000000LL,1));
 segment.ingest(sample(12990000000LL,1));
 check(segment.match(12985000000LL,13000000000LL)["reason"]=="sync_invalid");
 std::cout<<"PASS dynamic mapping, overflow, matching, reset and semantics gates\n";
}
