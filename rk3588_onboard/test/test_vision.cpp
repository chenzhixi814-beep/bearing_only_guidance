#include "rk3588_onboard/vision.hpp"
#include <cassert>
using namespace onboard;
static void put(std::array<uint8_t,32> &b,int offset,uint64_t value,int size){
    for(int i=0;i<size;++i)b[offset+i]=uint8_t(value>>(8*i));
}
static void checksum(std::array<uint8_t,32> &b){unsigned n=0;for(int i=0;i<31;++i)n+=b[i];b[31]=uint8_t(n);}
static auto packet(uint32_t id,uint64_t capture){
    std::array<uint8_t,32> b{};b[0]=0xee;b[1]=0x16;b[2]=4;b[4]=1;b[30]=0xb;
    put(b,10,id,4);put(b,14,capture,8);put(b,22,capture+1000000,8);checksum(b);return b;
}
int main(){
    auto config=VisionConfig::parse({{"mapping_verified",true},{"units","deg"},{"alpha_source","y"},{"beta_source","x"},{"alpha_sign",1},{"beta_sign",-1}});
    const uint64_t t=10000000000ULL;auto b=packet(1,t);put(b,6,1000,2);checksum(b);
    VisionAdapter a(config,"test");auto r=a.ingest(b.data(),32,t+2000000);
    assert(r.observation&&r.observation->valid&&r.observation->stamp==bog::Time(t)&&!r.frame.approximate());
    auto los=bog::los_ned(r.observation->alpha,r.observation->beta,bog::Quat::Identity(),std::acos(-1.)/2);
    assert(los.x()>0&&los.y()>0&&std::abs(los.z())<1e-10); // right => east/body right
    assert(a.ingest(b.data(),32,t+3000000).reason=="duplicate");
    b=packet(2,t+10000000);put(b,8,1000,2);checksum(b);r=a.ingest(b.data(),32,t+12000000);
    los=bog::los_ned(r.observation->alpha,r.observation->beta,bog::Quat::Identity(),std::acos(-1.)/2);
    assert(los.x()>0&&los.z()<0&&std::abs(los.y())<1e-10); // up => negative NED down
    auto conflict=b;conflict[6]=1;checksum(conflict);assert(a.ingest(conflict.data(),32,t+13000000).reason=="same_frame_conflict");
    auto old=packet(1,t+20000000);assert(a.ingest(old.data(),32,t+22000000).reason=="out_of_order_or_restart");
    a.reset();assert(a.ingest(old.data(),32,t+22000000).observation->epoch==1);
    auto lost=packet(2,t+30000000);lost[30]=0xa;checksum(lost);r=a.ingest(lost.data(),32,t+32000000);
    assert(r.observation&&!r.observation->valid&&r.observation->status==3);
    auto approximate=packet(3,t+40000000);approximate[30]=0xf;checksum(approximate);
    r=a.ingest(approximate.data(),32,t+42000000);
    assert(r.reason=="accepted"&&r.frame.approximate());
    assert(r.observation&&r.observation->valid&&r.observation->stamp==bog::Time(t+40000000));
    auto no_capture=packet(4,t+50000000);no_capture[30]=13;checksum(no_capture);
    assert(a.ingest(no_capture.data(),32,t+52000000).reason=="capture_time_invalid");
    auto future=packet(5,t+60000000);assert(a.ingest(future.data(),32,t+59000000).reason=="future_capture");
    auto stale=packet(6,t+70000000);stale[30]=15;checksum(stale);
    assert(a.ingest(stale.data(),32,t+200000000).reason=="capture_expired");
    auto invalid=packet(7,t+80000000);put(invalid,22,t+70000000,8);checksum(invalid);
    assert(a.ingest(invalid.data(),32,t+82000000).reason=="result_time_order");
    invalid=packet(7,t+80000000);invalid[31]^=1;assert(!VisionFrame::decode(invalid.data(),32).valid);
    assert(!VisionFrame::decode(b.data(),31).valid);assert(!VisionFrame::decode(b.data(),33).valid);
    invalid=packet(7,t);invalid[4]=0;checksum(invalid);assert(VisionFrame::decode(invalid.data(),32).error=="legacy_version");
    invalid[4]=2;checksum(invalid);assert(VisionFrame::decode(invalid.data(),32).error=="unsupported_version");
    invalid=packet(7,t);invalid[30]|=0x80;checksum(invalid);assert(VisionFrame::decode(invalid.data(),32).error=="reserved_bits");
    invalid=packet(7,t);put(invalid,6,0x8000,2);put(invalid,8,0xffff,2);checksum(invalid);
    assert(VisionFrame::decode(invalid.data(),32).x_raw==-32768&&VisionFrame::decode(invalid.data(),32).y_raw==-1);
    VisionAdapter wrap(config,"wrap");b=packet(0xffffffff,t);assert(wrap.ingest(b.data(),32,t+2000000).observation);
    b=packet(0,t+10000000);assert(wrap.ingest(b.data(),32,t+12000000).observation);
    b=packet(1,t+20000000);b[5]=0x20;checksum(b);assert(wrap.ingest(b.data(),32,t+22000000).reason=="video_mode_changed");
    wrap.reset();assert(wrap.ingest(b.data(),32,t+22000000).observation);
    VisionAdapter diagnostic(VisionConfig{},"diag");assert(diagnostic.ingest(b.data(),32,t+22000000).reason=="mapping_unverified");
}
