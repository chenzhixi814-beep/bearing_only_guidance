#include "rk3588_onboard/control_runtime.hpp"
#include <cassert>
using namespace onboard;
static bog::GuidanceConfig config() {
    bog::GuidanceConfig c{{3,30,1,2,2,60},{1./6,.03,1}};
    c.allow_unobserved_hold=true; return c;
}
static void heartbeat(BoardControl &c, bog::Time t, bool offboard=false) {
    mavlink_message_t m{};
    mavlink_msg_heartbeat_pack(1,1,&m,MAV_TYPE_QUADROTOR,MAV_AUTOPILOT_PX4,
        MAV_MODE_FLAG_CUSTOM_MODE_ENABLED|(offboard?MAV_MODE_FLAG_SAFETY_ARMED:0),
        offboard?6u<<16:3u<<16,MAV_STATE_ACTIVE);
    c.frame(m,t);
}
static onboard_odometry sample(bog::Time t, unsigned epoch=0) {
    onboard_odometry o{};o.mapped=1;o.sample_ns=t;o.received_ns=t;o.epoch=epoch;
    o.value.q[0]=1;o.value.z=-3;return o;
}
int main(int argc,char **argv) {
    assert(argc==2);ControlLog log(argv[1]);
    const bog::Time start=10000000000LL;
    onboard_timesync sync{};sync.samples=5;sync.last=start;
    uint8_t bytes[MAVLINK_MAX_PACKET_LEN];int64_t until=0;
    {
        BoardControl dry(config(),.85,.18,false,log);
        heartbeat(dry,start);auto o=sample(start);dry.sample(sync,&o,start,"ready");dry.cycle(sync,start,true);
        assert(!dry.take(start,1,bytes,until));
    }
    {
        auto c=config();c.allow_unobserved_hold=false;
        BoardControl gated(c,.85,.18,true,log);
        heartbeat(gated,start);auto o=sample(start);gated.sample(sync,&o,start,"ready");gated.cycle(sync,start,true);
        assert(!gated.take(start,1,bytes,until));
    }
    BoardControl c(config(),.85,.18,true,log);
    for(int i=0;i<60;++i) {
        auto now=start+i*BoardControl::period;heartbeat(c,now);
        auto o=sample(now);o.value.x=i;c.sample(sync,&o,now,"ready");c.cycle(sync,now,true);
        int n=c.take(now,1,bytes,until);assert(n>0&&until==now+bog::age);
        onboard_parser p{};mavlink_message_t m{};bool parsed=false;
        for(int j=0;j<n;++j)if(onboard_parse(&p,bytes[j],&m))parsed=true;
        assert(parsed&&m.msgid==84);
        mavlink_set_position_target_local_ned_t target{};mavlink_msg_set_position_target_local_ned_decode(&m,&target);
        assert(target.x==0&&target.z==-3); // target must not follow the aircraft
        if(i==59) {
            // Fault between encoding and first write cancels this packet.
            auto stale=now+bog::age+1;c.cycle(sync,stale,true);
            assert(!c.hooks.valid_packet(stale,&c));c.sent(stale);
            assert(!c.take(stale,1,bytes,until));
        } else c.sent(now);
    }
    // Position holding must survive missing velocity, while tracking cannot use it.
    {
        BoardControl hold(config(),.85,.18,true,log);heartbeat(hold,start);
        auto o=sample(start);o.value.vx=std::numeric_limits<float>::quiet_NaN();
        hold.sample(sync,&o,start,"ready");hold.cycle(sync,start,true);
        assert(hold.take(start,1,bytes,until)>0);hold.sent(start);
        o.sample_ns=start+BoardControl::period;
        hold.sample(sync,&o,o.sample_ns,"ready");hold.cycle(sync,o.sample_ns,true);
        assert(hold.take(o.sample_ns,1,bytes,until)>0);
    }
    // Explicit newer manual non-Offboard report permits fresh priming.
    auto now=start+1300000000LL;c.request_rearm();heartbeat(c,now);
    auto o=sample(now);c.sample(sync,&o,now,"ready");c.cycle(sync,now,true);
    assert(c.take(now,1,bytes,until)>0);c.sent(now);
    // Estimator reset while engaged requires another manual exit.
    now+=BoardControl::period;heartbeat(c,now,true);o=sample(now,1);
    c.sample(sync,&o,now,"ready");c.cycle(sync,now,true);assert(!c.take(now,1,bytes,until));
    // The same estimator and guidance core produce attitude/thrust after a
    // caller supplies time-aligned observations. No CLI fake-target generator.
    {
        BoardControl tracking(config(),.85,.18,true,log);bool saw_attitude=false;
        bog::Guidance direct(config());bog::LosEstimator direct_estimator(0,.85,.18);
        for(int i=0;i<30;++i) {
            auto t=start+i*BoardControl::period;heartbeat(tracking,t,i>=5);
            auto state=sample(t);state.value.vx=5;
            tracking.sample(sync,&state,t,"ready");
            bog::OdometryState input{t,bog::Quat::Identity(),{0,0,-3},{5,0,0},0};
            direct.odometry(input);direct_estimator.odometry(input);
            if(i>=5) {
                bog::Observation observation{t-10000000,.1,.1,true,"test",0,{},"",t};
                tracking.observe(observation);direct_estimator.observe(observation);
            }
            tracking.cycle(sync,t,true);
            direct.mode({t,i>=5,i>=5});direct.intention(t,true);
            auto estimate=direct_estimator.tick(t);if(i>=5)direct.estimate(estimate);
            auto expected=direct.tick(t);
            int n=tracking.take(t,1,bytes,until);
            assert(bool(n)==expected.send);
            if(!n)continue;
            onboard_parser parser{};mavlink_message_t message{};
            for(int b=0;b<n;++b)if(onboard_parse(&parser,bytes[b],&message))
                saw_attitude=saw_attitude||message.msgid==82;
            if(message.msgid==82) {
                assert(expected.interface==bog::Interface::attitude&&expected.attitude);
                mavlink_set_attitude_target_t a{};mavlink_msg_set_attitude_target_decode(&message,&a);
                const auto q=expected.attitude->quaternion;
                assert(std::abs(a.q[0]-q.w())<1e-6&&std::abs(a.q[1]-q.x())<1e-6);
                assert(std::abs(a.q[2]-q.y())<1e-6&&std::abs(a.q[3]-q.z())<1e-6);
                assert(std::abs(a.thrust-expected.attitude->thrust)<1e-6&&a.type_mask==7);
            } else {
                assert(message.msgid==84&&expected.interface==bog::Interface::position);
                mavlink_set_position_target_local_ned_t a{};mavlink_msg_set_position_target_local_ned_decode(&message,&a);
                assert(std::abs(a.x-expected.position.x())<1e-6&&std::abs(a.y-expected.position.y())<1e-6);
                assert(std::abs(a.z-expected.position.z())<1e-6&&std::abs(a.yaw-expected.heading)<1e-6);
                assert(a.type_mask==2552&&a.coordinate_frame==MAV_FRAME_LOCAL_NED);
            }
            tracking.sent(t);direct.published(expected);
        }
        assert(saw_attitude);
    }
    log.close();assert(!log.failed);
}
