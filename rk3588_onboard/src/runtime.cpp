// 板载运行入口（不依赖 ROS）：
//   replay  resolved.json < events.jsonl  离线运行核心，并记录测试控制消息。
//   inspect resolved.json < rx.bin       统计原始 MAVLink 文件中的有效帧。
//   preview resolved.json rx.bin         跟随探针日志，持续输出未就绪诊断。
// resolved.json 是从现有配置导出的完整快照；当前仿真参数不代表实机标定。
// 本程序不打开串口，也没有能向飞控发送控制设定值的传输接口。

#include "rk3588_onboard/mavlink.hpp"
#include "bearing_only_guidance_core/runtime/event_runner.hpp"
#include <iomanip>
#include <chrono>
#include <thread>
#include <csignal>
// 信号处理器只修改退出标志，主循环随后自行结束；不在处理器内执行 I/O。
static volatile std::sig_atomic_t running=1;
static void stop(int){running=0;}
// 统一退出码：参数数量不足为 2；下方捕获的异常为 1；正常结束为 0。
// replay 直接返回共享回放器的退出码，由回放器报告事件错误。
int main(int argc,char **argv){
 if(argc<3){std::cerr<<"usage: onboard_runtime replay|inspect resolved.json [--test-reference]\n";return 2;}
 try{
  std::string mode=argv[1];
  // 一、离线回放：事件解析、LOS 估计与制导状态机均复用核心 event_runner。
  if(mode=="replay"){
   // 测试目标 system=1，component 使用编码器默认值 1；不是在线发现的身份。
   onboard::ControlCodec codec(1);
   // 去掉 mode 参数后，回放器将 argv[1] 视为配置路径。
   // stdin 读事件，stdout 保持原核心 JSONL，stderr 单独记录编码测试结果。
   // lambda 是每次核心 tick 后的观察回调，捕获上面的 codec 供编码使用。
   return bog::runtime::run_events(argc-1,argv+1,std::cin,std::cout,std::cerr,[&](const bog::ControlOutput&o){
    // send 表示核心本次希望发布；这里只编码，不进行物理发送。
    if(!o.send)return;
    // stamp 和有效期均为 ns，沿用事件时间域；100000000 ns = 100 ms。
    // 这里以事件时刻检查编码有效期，不是对真实链路延迟的验收。
    // 姿态接口使用 Hamilton wxyz 四元数及归一化推力；位置接口使用 NED m/rad。
    std::vector<std::uint8_t> b;
    if(o.interface==bog::Interface::attitude&&o.attitude){auto&q=o.attitude->quaternion;b=codec.attitude(o.stamp,o.stamp+100000000,{q.w(),q.x(),q.y(),q.z()},o.attitude->thrust);}
    else if(o.interface==bog::Interface::position)b=codec.position(o.stamp,o.stamp+100000000,{o.position.x(),o.position.y(),o.position.z()},o.heading);
    // 每个字节输出两位十六进制；最后切回十进制，避免影响后续时间戳。
    // physical_control_tx 固定为 0，明确区分“编码成功”和“发给飞控”。
    std::cerr<<"{\"stamp\":"<<o.stamp<<",\"test_packet_hex\":\"";
    for(auto v:b)std::cerr<<std::hex<<std::setw(2)<<std::setfill('0')<<unsigned(v);
    std::cerr<<std::dec<<"\",\"physical_control_tx\":0}\n";
   });
  }
  // 二、在线日志预览：串口仍由探针独占，本分支仅跟随它写出的 rx.bin。
  if(mode=="preview"){
   if(argc!=4)throw std::invalid_argument("preview resolved.json rx.bin");
   // false 表示不启用测试参考模式。这里只创建制导实例，未创建视觉估计器。
   auto j=bog::runtime::read(argv[2]);bog::Guidance core(bog::runtime::config(j,false));
   std::ifstream raw(argv[3],std::ios::binary);if(!raw)throw std::runtime_error("cannot open raw stream");
   // Receiver 保存解析状态、PX4 身份和遥测缓存，不会自动向核心喂数据。
   // report 是上次显示时间（ns），offset 是已消费的文件字节数。
   onboard::Receiver rx;std::signal(SIGINT,stop);std::signal(SIGTERM,stop);onboard::Time report=0;std::streamoff offset=0;
   while(running){
    // steady_clock 为本机单调时钟。now 是本轮文件读取时间，
    // 不是探针原始接收时间，更不是相机曝光或飞控采样时间。
    auto now=std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
    // 消费当前可读字节；同一轮字节都带本轮 now，仅供读取活动诊断。
    // 到 EOF 后 clear 清除流状态，seekg 回到已消费位置，下一轮才能继续读新增内容。
    char b;while(raw.get(b)){rx.byte(static_cast<std::uint8_t>(b),now);offset++;}raw.clear();raw.seekg(offset);
    // 真实输入尚缺采样时间、重置、估计有效性和视觉契约，因此不调用核心输入接口。
    // 只推进核心 tick，保留 preview/不发送状态；rx.armed 也仅用于下面的显示。
    auto out=core.tick(now);
    // 最多约每秒输出一次 JSON 诊断。reader_activity_fresh 只检查最近读取的心跳，
    // 不能作为原始消息或传感器的新鲜度依据；core_input_ready 当前明确固定为 false。
    if(now-report>=1000000000LL){auto record=bog::runtime::output(out);record["core_input_ready"]=false;record["contract_reason"]="missing verified sample time, reset, estimator validity and visual input";record["physical_control_tx"]=0;record["timestamp_semantics"]="raw reader time, not original receive or sample time";record["px4_system"]=rx.system;record["reader_activity_fresh"]=rx.fresh(now);record["armed"]=rx.armed;std::cout<<record.dump()<<std::endl;report=now;}
    // 每轮工作后休眠 20 ms，目标约 50 Hz；这不是严格定周期，实际还包含读取耗时。
    // 核心 tick、1 Hz 显示与遥测/视觉采样频率是不同概念。
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
   }
   return 0;
  }
  // 三、离线诊断：除上述两种模式外，仅接受 inspect。
  if(mode!="inspect")throw std::invalid_argument("unknown mode");
  // 读取并构造核心配置以检查配置合法性；此分支不运行制导 tick。
  auto j=bog::runtime::read(argv[2]);auto c=bog::runtime::config(j,false);bog::Guidance guidance(c);
  onboard::Receiver receiver;char b;std::uint64_t count=0;
  // 每解析出一个 CRC 有效的完整帧就计数（包含非 PX4 来源），不是按字节计数。
  // 离线文件没有原始接收时刻，传 0 占位，不用于时间同步或新鲜度判断。
  while(std::cin.get(b))if(receiver.byte(static_cast<std::uint8_t>(b),0))count++;
  std::cout<<"{\"frames\":"<<count<<",\"px4_system\":"<<receiver.system<<",\"core_input_ready\":false,\"reason\":\"missing sample time validity reset and visual contracts\",\"physical_control_tx\":0}\n";
  return 0;
 // 配置、文件打开、模式或编码等异常统一输出到 stderr，并返回失败。
 }catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}
}
