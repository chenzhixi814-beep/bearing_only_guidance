#include "rk3588_onboard/mavlink.hpp"
#include <cassert>
#include "rk3588_onboard/timesync.h"
#include "rk3588_onboard/core_adapter.hpp"
int main(){
 onboard_timesync sync{};
 for(int i=1;i<=5;i++){sync.pending=i*1000000000LL;assert(onboard_sync_reply(&sync,sync.pending+500000,sync.pending,sync.pending+1000000));}
 assert(onboard_sync_valid(&sync,5001000000LL));assert(!onboard_sync_valid(&sync,9000000000LL));
 onboard::Observation obs;bool invalid=false;try{onboard::core_observation(obs);}catch(const std::invalid_argument&){invalid=true;}assert(invalid);obs.sample_ns=100;obs.run_id="fixture";obs.status=onboard::VisualStatus::valid;assert(onboard::core_observation(obs).valid);
 // Missing position validity must not block a complete velocity contract.
 bog::GuidanceConfig config{{3,30,1,2,2,60},{1./6,.03,1}};
 bog::Guidance guidance(config);bog::LosEstimator estimator(0,.85,.182144335206);
 onboard::LocalState local;local.sample_ns=1000000000;local.velocity={2,0,0};
 local.velocity_valid=true;local.resets=std::array<unsigned,5>{0,0,0,0,0};
 local.position={bog::nan(),bog::nan(),bog::nan()};
 onboard::feed_local(estimator,guidance,local,.4);
 local.velocity_valid.reset();invalid=false;
 try{onboard::feed_local(estimator,guidance,local,.4);}catch(const std::invalid_argument&){invalid=true;}
 assert(invalid);
 onboard::ControlCodec codec(1);
 bool overflow_rejected=false;try{codec.position(1,2,{1e300,0,0},0);}catch(const std::invalid_argument&){overflow_rejected=true;}assert(overflow_rejected);onboard::Receiver rx;
 auto wire=codec.attitude(1000000000,1100000000,{1,0,0,0},.5);
 std::optional<mavlink_message_t> msg;for(auto b:wire)if(auto m=rx.byte(b,0))msg=m;
 assert(msg&&msg->msgid==82);mavlink_set_attitude_target_t a{};mavlink_msg_set_attitude_target_decode(&*msg,&a);assert(a.type_mask==7&&a.thrust==.5&&a.target_system==1);
 wire=codec.position(1000000000,1100000000,{1,2,-3},.4);for(auto b:wire)if(auto m=rx.byte(b,0))msg=m;
 assert(msg->msgid==84);mavlink_set_position_target_local_ned_t p{};mavlink_msg_set_position_target_local_ned_decode(&*msg,&p);assert(p.type_mask==2552&&p.z==-3&&p.coordinate_frame==MAV_FRAME_LOCAL_NED);
 bool rejected=false;try{codec.attitude(2,1,{1,0,0,0},.5);}catch(const std::invalid_argument&){rejected=true;}assert(rejected);
 mavlink_message_t hb{};mavlink_msg_heartbeat_pack(255,190,&hb,MAV_TYPE_GCS,MAV_AUTOPILOT_INVALID,128,0,0);for(auto b:onboard::packet(hb))rx.byte(b,0);assert(!rx.system);
 mavlink_msg_heartbeat_pack(1,1,&hb,2,MAV_AUTOPILOT_PX4,0,0,0);for(auto b:onboard::packet(hb))rx.byte(b,100);assert(rx.system==1&&rx.fresh(100)&&!rx.fresh(3000000100LL));
}
