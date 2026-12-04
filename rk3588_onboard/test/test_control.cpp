#include "rk3588_onboard/control_runtime.hpp"
#include <cassert>
using namespace onboard;
namespace onboard {
    struct BoardControlTestAccess {
        static std::optional<double> current_thrust(const BoardControl &controller,
                                                    bog::Time now) {
            return controller.current_thrust(now);
        }
        static void make_position_unencodable(BoardControl &controller) {
            assert(controller.latest_);
            controller.latest_->position.x() =
                std::numeric_limits<double>::max();
        }
    };
}
static bog::GuidanceConfig config() {
    bog::GuidanceConfig c{{3,30,1,2,2,60},{1./6,.03,1}};
    return c;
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
    {
        bog::StateBuffer b;
        bog::OdometryState a{1000000000,bog::Quat::Identity(),{0,0,0},{0,2,4},1};
        auto z=a;z.stamp+=80000000;z.position={8,16,24};z.velocity={8,10,12};
        z.attitude=bog::Quat(Eigen::AngleAxisd(1.,bog::Vec::UnitZ()));
        b.add(a);b.add(z);
        auto m=b.at(a.stamp+20000000,z.stamp);assert(m);
        assert(std::abs(m->fraction-.25)<1e-12);
        assert((m->state.position-bog::Vec(2,4,6)).norm()<1e-12);
        assert((m->state.velocity-bog::Vec(2,4,6)).norm()<1e-12);
        assert(std::abs(bog::yaw(m->state.attitude)-.25)<1e-12);
        assert(b.at(a.stamp,z.stamp));assert(!b.at(a.stamp-1,z.stamp));
        assert(!b.at(z.stamp+1,z.stamp));assert(!b.at(a.stamp+1,a.stamp));
        z.attitude.coeffs() *= -1;
        b.add(z);
        auto sign=b.at(a.stamp+20000000,z.stamp);
        assert(sign && std::abs(bog::yaw(sign->state.attitude)-.25)<1e-12);
        z.velocity.x()=std::numeric_limits<double>::quiet_NaN();b.add(z);
        auto invalid=b.at(a.stamp+20000000,z.stamp);
        assert(invalid && !invalid->state.velocity.allFinite() && invalid->state.position.allFinite());
        z.epoch=2;b.add(z);assert(!b.at(a.stamp+1,z.stamp));
        b.samples.clear();b.add(a);z.epoch=1;z.stamp=a.stamp+100000001;b.add(z);
        assert(!b.at(a.stamp+1,z.stamp));
        // A late right sample may be added after the first query failed.
        bog::StateBuffer late;
        bog::OdometryState l{1000000000,bog::Quat::Identity(),{0,0,0},{0,2,4},1};
        late.add(l);
        assert(!late.at(l.stamp+20000000,l.stamp));
        auto r=l;r.stamp+=80000000;r.position={8,16,24};r.velocity={8,10,12};
        late.add(r);
        auto late_m=late.at(l.stamp+20000000,r.stamp);
        assert(late_m&&std::abs(late_m->fraction-.25)<1e-12);
    }
    assert(argc==2);ControlLog log(argv[1]);
    const bog::Time start=10000000000LL;
    onboard_timesync sync{};sync.samples=5;sync.last=start;
    uint8_t bytes[MAVLINK_MAX_PACKET_LEN];int64_t until=0;
    {
        BoardControl controller(config(), .85, .18, false, log);
        const auto current = [&](bog::Time now) {
            return BoardControlTestAccess::current_thrust(controller, now);
        };
        const auto feedback = [&](uint8_t sys, uint8_t comp, uint8_t mask, float thrust) {
            const float q[4]{1, 0, 0, 0};
            mavlink_message_t message{};
            mavlink_msg_attitude_target_pack(sys, comp, &message, 0, mask, q, 0, 0, 0, thrust);
            controller.frame(message, start);
        };
        feedback(1, 1, 0, .5f);
        assert(!current(start)); // No PX4 identified.
        heartbeat(controller, start);
        feedback(2, 1, 0, .6f);
        feedback(1, 2, 0, .6f);
        assert(!current(start));
        feedback(1, 1, 0, .5f);
        assert(current(start) == .5 && current(start + 1000000000LL) == .5);
        assert(!current(start + 1000000001LL));
        feedback(1, 1, 64, .5f);
        assert(!current(start));
        feedback(1, 1, 0, 1.1f);
        assert(!current(start));
    }
    {
        auto cfg=config();
        bog::Guidance waiting(cfg);
        waiting.invalidate("sync invalid");
        waiting.mode({start,false,false});
        waiting.intention(start,false);
        waiting.odometry({start,bog::Quat::Identity(),{0,0,-3},{0,0,0},0});
        auto output=waiting.tick(start);
        assert(output.state=="preview" && output.reason=="waiting for visual observation");
        assert(!output.send && output.heartbeat && !output.attitude);
        auto stale=waiting.tick(start+1200000001LL);
        assert(stale.reason!="waiting for visual observation" && !stale.send);
    }
    {
        BoardControl dry(config(),.85,.18,false,log);
        heartbeat(dry,start);auto o=sample(start);dry.sample(sync,&o,start,"ready");dry.cycle(sync,start,true);
        assert(!dry.take(start,1,bytes,until));
    }
    {
        auto c=config();
        BoardControl gated(c,.85,.18,true,log);
        heartbeat(gated,start);auto o=sample(start);gated.sample(sync,&o,start,"ready");gated.cycle(sync,start,true);
        assert(gated.take(start,1,bytes,until)>0);
    }
    {
        BoardControl sitl(config(), .85, .18, true, log, true);
        heartbeat(sitl, start);
        auto send = [&](bog::Time t) {
            sitl.cycle(sync, t, true);
            if (sitl.take(t, 1, bytes, until) <= 0)
                return false;
            sitl.sent(t);
            return true;
        };
        auto future = [&](bog::Time t) {
            auto o = sample(t);
            o.mapped = 0;
            o.value.time_usec = (t + 1000000) / 1000;
            sitl.sample(sync, &o, t, "future_sample");
        };
        auto first = sample(start);
        sitl.sample(sync, &first, start, "ready");
        assert(send(start));
        future(start + BoardControl::period);
        assert(send(start + BoardControl::period));
        const auto recovered = start + 2 * BoardControl::period;
        auto fresh = sample(recovered);
        sitl.sample(sync, &fresh, recovered, "ready");
        assert(send(recovered));
        for (auto t = recovered + BoardControl::period; t < recovered + bog::age;
             t += BoardControl::period) {
            future(t);
            assert(send(t));
        }
        const auto stale = recovered + bog::age + 1;
        future(stale);
        assert(!send(stale));
        const auto next = stale + BoardControl::period;
        auto fresh_after_latch = sample(next);
        sitl.sample(sync, &fresh_after_latch, next, "ready");
        assert(!send(next));
    }
    for (bool sitl_enabled : {false, true}) {
        BoardControl strict(config(), .85, .18, true, log, sitl_enabled);
        heartbeat(strict, start);
        auto first = sample(start);
        strict.sample(sync, &first, start, "ready");
        strict.cycle(sync, start, true);
        assert(strict.take(start, 1, bytes, until) > 0);
        strict.sent(start);
        const auto next = start + BoardControl::period;
        auto future = sample(next);
        future.mapped = 0;
        future.value.time_usec = (next + (sitl_enabled ? 3000000 : 1000000)) / 1000;
        strict.sample(sync, &future, next, "future_sample");
        strict.cycle(sync, next, true);
        assert(!strict.take(next, 1, bytes, until));
    }
    // Offboard sends the frozen point while the clock is invalid and during recovery.
    for (bool sitl_recovery : {false, true}) {
        for (bool offboard : {false, true}) {
            BoardControl controller(config(), .85, .18, true, log, false, sitl_recovery);
            auto step = [&](onboard_timesync &clock, bog::Time t, bool odometry) {
                if (odometry) {
                    auto o = sample(t, clock.epoch);
                    controller.sample(clock, &o, t, "ready");
                }
                controller.cycle(clock, t, true);
                if (controller.take(t, 1, bytes, until) <= 0)
                    return false;
                controller.sent(t);
                return true;
            };
            auto clock = sync;
            heartbeat(controller, start);
            assert(step(clock, start, true));
            auto t = start + BoardControl::period;
            heartbeat(controller, t, offboard);
            onboard_sync_reset(&clock);
            assert(step(clock, t, false) == offboard);
            t += BoardControl::period;
            clock.last = t;
            clock.samples = 5;
            assert(step(clock, t, false) == offboard); // Only the frozen point is usable.
            t += BoardControl::period;
            heartbeat(controller, t);
            for (unsigned cycle = 0; cycle < 6; ++cycle, t += BoardControl::period) {
                const bool sent = step(clock, t, true);
                if (cycle == 5)
                    assert(sent);
            }
            if (sitl_recovery && !offboard) {
                controller.fault("serial disconnect");
                t += BoardControl::period;
                assert(!step(clock, t, true));
            }
        }
    }
    {
        BoardControl controller(config(), .85, .18, true, log);
        auto clock = sync;
        heartbeat(controller, start, true);
        auto initial = sample(start);
        initial.value.x = 4;
        controller.sample(clock, &initial, start, "ready");
        for (unsigned i = 0; i < 13; ++i) {
            const auto now = start + i * BoardControl::period;
            if (i == 1)
                onboard_sync_reset_reason(&clock, "odometry_sample_time_reversed");
            if (i == 7) {
                clock.samples = 5;
                clock.last = now;
                ++clock.epoch;
                clock.epoch_reason = "odometry_reset_counter_changed";
            }
            if (i >= 7) {
                auto updated = sample(now, clock.epoch);
                updated.value.x = 19;
                controller.sample(clock, &updated, now, "ready");
            }
            controller.cycle(clock, now, i < 2 || i >= 7);
            const int size = controller.take(now, 1, bytes, until);
            assert(size > 0 && controller.hooks.valid_packet(now, &controller));
            onboard_parser parser{};
            mavlink_message_t message{};
            bool parsed = false;
            for (int j = 0; j < size; ++j)
                parsed |= onboard_parse(&parser, bytes[j], &message);
            assert(parsed && message.msgid == MAVLINK_MSG_ID_SET_POSITION_TARGET_LOCAL_NED);
            mavlink_set_position_target_local_ned_t target{};
            mavlink_msg_set_position_target_local_ned_decode(&message, &target);
            assert(target.x == 4 && target.z == -3 && target.yaw == 0);
            controller.sent(now);
        }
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
        assert(target.x==i&&target.z==-3); // Prewarm follows the latest position.
        if(i==59) {
            // Model the serial owner's completion callback after a latch. In
            // the serial loop this callback can still occur when the frame
            // was already partially written; sent() rejects the contents, but
            // serial_total_ counts the completed write.
            auto stale=now+bog::age+1;c.cycle(sync,stale,true);
            assert(!c.hooks.valid_packet(stale,&c));c.sent(stale);
            auto counters=c.summary();
            assert(counters.at("serial_total").get<unsigned long>()==60);
            assert(counters.at("sent_total").get<unsigned long>()==59);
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
    // An estimator reset establishes a new tracking segment without latching.
    now += BoardControl::period;
    heartbeat(c, now, true);
    auto reset_clock = sync;
    reset_clock.epoch = 1;
    reset_clock.epoch_reason = "odometry_reset_counter_changed";
    o = sample(now, 1);
    c.sample(reset_clock, &o, now, "ready");
    c.cycle(reset_clock, now, true);
    assert(c.take(now, 1, bytes, until) > 0);
    // The same estimator and tracking core produce attitude/thrust after a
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
            assert(bool(n)==(expected.send || (!expected.engaged && expected.heartbeat &&
                   expected.interface==bog::Interface::position)));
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
            tracking.sent(t);if(expected.send)direct.published(expected);
        }
        assert(saw_attitude);
    }
    {
        BoardControl lost(config(), .85, .18, true, log);
        heartbeat(lost, start, true);
        lost.observe({start, 0, 0, false, "vision", 0, 3, "vendor_target_lost", start});
        const int length = lost.take(start, 1, bytes, until);
        assert(length > 0);
        onboard_parser parser{};
        mavlink_message_t message{};
        for (int i = 0; i < length; ++i)
            onboard_parse(&parser, bytes[i], &message);
        assert(message.msgid == MAVLINK_MSG_ID_COMMAND_LONG);
        mavlink_command_long_t request{};
        mavlink_msg_command_long_decode(&message, &request);
        assert(request.command == 176 && request.param2 == 3);
        onboard_tx_result write{};
        write.outcome = ONBOARD_TX_COMPLETE;
        lost.tx_result(write);
        lost.observe({start + 1, 0, 0, true, "vision", 0, {}, "vendor_valid", start + 1});
        assert(!lost.take(start + BoardControl::period, 1, bytes, until));
        assert(lost.take(start + 250000000, 1, bytes, until) > 0);
        lost.tx_result(write);
        mavlink_msg_command_ack_pack(1, 1, &message, 176, MAV_RESULT_DENIED,
                                     0, 0, 1, 191);
        lost.frame(message, start + 260000000);
        assert(!lost.take(start + 500000000, 1, bytes, until));
        heartbeat(lost, start + 600000000);
        assert(!lost.take(start + 600000000, 1, bytes, until));
    }
    // Dedicated log for the counters written by ControlLog::finish().
    {
        const std::string fields_path=std::string(argv[1])+".fields";
        ControlLog fields_log(fields_path);
        BoardControl fields(config(),.85,.18,true,fields_log);
        unsigned encoded=0,sent=0;
        for(int i=0;i<4;++i) {
            const auto t=start+i*BoardControl::period;
            heartbeat(fields,t,i>=1);
            auto state=sample(t);state.value.vx=5;
            fields.sample(sync,&state,t,"ready");
            fields.cycle(sync,t,true);
            if(fields.take(t,1,bytes,until)>0){
                ++encoded;fields.sent(t);++sent;
                // The live serial owner reports the terminal write state; model
                // that callback here so control_write is covered.
                onboard_tx_result done{};
                done.now_ns=t+1000000LL;done.outcome=ONBOARD_TX_COMPLETE;
                done.reason="complete";done.bytes=65;done.msgid=84;done.frame_bytes=65;
                fields.tx_result(done);
            }
        }
        fields_log.finish(0,"control_stop",fields.summary());
        std::ifstream saved(fields_path);std::string l;
        unsigned encoded_rows=0,sent_rows=0,dropped=0;
        bool saw_cycle=false;
        while(std::getline(saved,l)) {
            auto j=bog::runtime::Json::parse(l);
            if(j.at("type")=="control_encoded")++encoded_rows;
            if(j.at("type")=="control_sent")++sent_rows;
            if(j.at("type")=="control_stop") {
                dropped=j.at("log_dropped").get<unsigned long>();
                assert(j.at("encoded_total").get<unsigned long>()>=encoded_rows);
                assert(j.at("serial_total").get<unsigned long>()>=sent_rows);
                assert(j.at("sent_total").get<unsigned long>()>=sent_rows);
                assert(j.at("priming_total").get<unsigned long>()<=j.at("sent_total").get<unsigned long>());
                assert(j.at("serial_total").get<unsigned long>()<=j.at("encoded_total").get<unsigned long>());
                if(!dropped) {
                    assert(j.at("encoded_total").get<unsigned long>()==encoded_rows);
                    assert(j.at("serial_total").get<unsigned long>()==encoded_rows);
                    assert(j.at("sent_total").get<unsigned long>()==sent_rows);
                }
            }
            if(j.at("type")=="control_cycle") {
                saw_cycle=true;
                assert(j.contains("display_reason")&&j.at("display_reason").is_string());
                assert(j.contains("estimate_forwarded")&&j.at("estimate_forwarded").is_boolean());
                assert(j.contains("estimator_status"));
                assert(j.contains("observation_stamp"));
                assert(j.contains("los_valid")&&j.at("los_valid").is_boolean());
                assert(j.contains("rate_valid")&&j.at("rate_valid").is_boolean());
                assert(j.contains("velocity_valid")&&j.at("velocity_valid").is_boolean());
                if(j.at("estimate_forwarded").get<bool>()) {
                    assert(j.at("estimator_status").is_number_integer());
                    assert(j.at("observation_stamp").is_number_integer());
                } else assert(j.at("estimator_status").is_null());
            }
        }
        assert(saw_cycle&&encoded_rows<=encoded&&sent_rows<=sent);
    }
    // Sending audit: permission block, retention on system mismatch, expiry.
    {
        BoardControl dry(config(),.85,.18,false,log);
        heartbeat(dry,start);auto o=sample(start);dry.sample(sync,&o,start,"ready");
        dry.cycle(sync,start,true);
        assert(!dry.take(start,1,bytes,until));
    }
    {
        BoardControl mismatch(config(),.85,.18,true,log);
        heartbeat(mismatch,start);auto o=sample(start);mismatch.sample(sync,&o,start,"ready");
        mismatch.cycle(sync,start,true);
        assert(!mismatch.take(start,2,bytes,until));
        mismatch.cycle(sync,start+BoardControl::period,true);
        assert(mismatch.take(start+BoardControl::period,1,bytes,until)>0);
        mismatch.sent(start+BoardControl::period);
        onboard_tx_result done{};
        done.now_ns=start+BoardControl::period+1000000LL;
        done.outcome=ONBOARD_TX_COMPLETE;done.reason="complete";
        done.bytes=65;done.msgid=84;done.frame_bytes=65;
        mismatch.tx_result(done);
    }
    {
        BoardControl late(config(),.85,.18,true,log);
        heartbeat(late,start);auto o=sample(start);late.sample(sync,&o,start,"ready");
        late.cycle(sync,start,true);
        assert(!late.take(start+bog::age+1,1,bytes,until));
    }
    {
        const std::string path = std::string(argv[1]) + ".encode-error";
        ControlLog failed_log(path);
        BoardControl failed(config(), .85, .18, true, failed_log);
        heartbeat(failed, start);
        auto odometry = sample(start);
        failed.sample(sync, &odometry, start, "ready");
        failed.cycle(sync, start, true);
        BoardControlTestAccess::make_position_unencodable(failed);
        assert(failed.hooks.take(start, 1, bytes, &until, failed.hooks.context) == -1);
        failed.close_pending();
        failed_log.finish(1, "control_stop", failed.summary());

        std::ifstream saved(path);
        std::string line;
        unsigned terminals = 0;
        while (std::getline(saved, line)) {
            auto row = bog::runtime::Json::parse(line);
            if (row.at("type") == "control_candidate") {
                assert(row.at("tx_id") == 1 && row.at("disposition") == "encoding_error");
                ++terminals;
            }
            assert(row.at("type") != "control_encoded" && row.at("type") != "control_write");
        }
        assert(terminals == 1);
    }
    {
        // Unverified sample semantics must survive as the odometry reason even
        // though the cycle's own block reason is odometry_stale.
        BoardControl unknown(config(),.85,.18,true,log);
        heartbeat(unknown,start);auto o=sample(start);o.mapped=0;
        unknown.sample(sync,&o,start,"sample_semantics_unverified");
        unknown.cycle(sync,start,true);
        assert(!unknown.take(start,1,bytes,until));
    }
    {
        BoardControl missing(config(), .85, .18, true, log);
        heartbeat(missing, start);
        auto odometry = sample(start);
        missing.sample(sync, &odometry, start, "ready");
        missing.cycle(sync, start, true);
        assert(missing.take(start, 1, bytes, until) > 0);
        missing.close_pending();
        missing.close_pending();
    }
    log.finish(0);assert(!log.failed);
    std::ifstream saved(argv[1]);std::string line,last;
    bool saw_forwarded=false,saw_disabled=false,saw_mismatch=false;
    bool saw_expired=false,saw_ready=false,saw_write=false,saw_sample=false;
    unsigned missing_results = 0;
    while(std::getline(saved,line)) {
        last=line;
        auto j=bog::runtime::Json::parse(line);
        if(j.at("type")=="control_cycle"&&j.at("estimate_forwarded").get<bool>())
            saw_forwarded=true;
        if(j.at("type")=="control_cycle") {
            assert(j.contains("cycle_id")&&j.at("cycle_id").is_number_unsigned());
            assert(j.contains("tx_block_reason"));
            assert(j.at("tx_block_reason").is_null()||
                   j.at("tx_block_reason").is_string());
            assert(j.contains("skipped_cycles")&&j.at("skipped_cycles").is_number_unsigned());
            if(j.at("tx_block_reason")=="tx_disabled")saw_disabled=true;
            if(j.at("tx_block_reason").is_null())assert(j.contains("tx_id"));
            if(j.contains("last_take_block")&&j.at("last_take_block")=="system_mismatch")
                saw_mismatch=true;
            if(j.contains("odometry_reason")&&
               j.at("odometry_reason")=="sample_semantics_unverified")
                saw_sample=true;
        }
        if(j.at("type")=="control_candidate"&&j.at("disposition")=="expired")
            saw_expired=true;
        if(j.at("type")=="control_ready")saw_ready=true;
        if(j.at("type")=="control_write") {
            saw_write=true;
            assert(j.contains("tx_id")&&j.at("tx_id").is_number_unsigned());
            assert(j.contains("result")&&j.at("result").is_string());
            if (j.at("reason") == "missing_transport_result") {
                assert(j.at("bytes_accepted").is_null());
                assert(j.at("msgid").is_null());
                ++missing_results;
            }
        }
    }
    assert(saw_forwarded&&saw_disabled&&saw_mismatch&&saw_expired&&saw_ready&&saw_write&&saw_sample);
    assert(missing_results == 1);
    auto stop=bog::runtime::Json::parse(last);
    assert(stop.at("type")=="control_stop");
    assert(stop.at("log_dropped").get<unsigned long>()==
           stop.at("log_dropped_contention").get<unsigned long>()+
           stop.at("log_dropped_queue_full").get<unsigned long>());
}
