#include "io/rm27/link.hpp"
#include "io/rm27/rotation.hpp"
#include "calibration/desktop_feed.hpp"
#include "tasks/auto_aim/pipeline.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"
#include <fmt/core.h>
#include <yaml-cpp/yaml.h>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <stdexcept>

namespace {
using namespace rm27;

// Only the visualization thread samples the board, once per second.
std::string board_load() {
  static uint64_t last_total=0, last_idle=0;
  std::string label, cpu="n/a", npu;
  uint64_t user,nice,system,idle,wait,irq,softirq,steal;
  if(std::ifstream("/proc/stat") >> label >> user >> nice >> system >> idle >> wait >> irq >> softirq >> steal) {
    idle+=wait;
    const auto total=user+nice+system+idle+irq+softirq+steal;
    if(last_total && total>last_total && idle>=last_idle)
      cpu=fmt::format("{:.0f}%",100.0*(1.0-double(idle-last_idle)/(total-last_total)));
    last_total=total;
    last_idle=idle;
  }
  std::getline(std::ifstream("/sys/kernel/debug/rknpu/load"),npu);
  return fmt::format("CPU {}  {}",cpu,npu.empty() ? "NPU n/a" : npu);
}

Settings settings(const YAML::Node& y) {
  Settings s;
  s.commissioned=y["commissioned"].as<bool>();
  s.allow_advice=y["auto_fire"].as<bool>();
  auto period=[&](const char* name) {
    auto n=y[name].as<uint32_t>();
    if(!n || n>1000) throw std::runtime_error(name);
    return n;
  };
  s.rx_ms=period("rx_timeout_ms");
  s.max_age_ms=period("max_age_ms");
  s.camera_ms=period("camera_timeout_ms");
  s.pose_ms=period("pose_tolerance_ms");
  if(y["camera_name"].as<std::string>()!="hikrobot" ||
     y["inference_backend"].as<std::string>()!="rknn" ||
     y["rknn_num_threads"].as<int>()!=3 || y["use_traditional"].as<bool>())
    throw std::runtime_error("hero requires HikRobot and three RKNN workers");
  auto values=[&](const char* key, size_t n){
    auto a=y[key].as<std::vector<double>>();
    if(a.size()!=n || !std::all_of(a.begin(),a.end(),[](double x){return std::isfinite(x);}))
      throw std::runtime_error(key);
    return a;
  };
  for(auto key:{"R_gimbal2imubody","R_camera2gimbal"}) {
    auto a=values(key,9);
    Eigen::Matrix3d r=Eigen::Map<Eigen::Matrix<double,3,3,Eigen::RowMajor>>(a.data());
    if(!r.isUnitary(1e-3) || std::abs(r.determinant()-1)>1e-3) throw std::runtime_error(key);
  }
  values("t_camera2gimbal",3);
  if(y["yaw_to_pitch_x_m"] && !std::isfinite(y["yaw_to_pitch_x_m"].as<double>()))
    throw std::runtime_error("yaw_to_pitch_x_m");
  values("distort_coeffs",5);
  auto k=values("camera_matrix",9);
  if(k[0]<=0 || k[4]<=0 || k[8]!=1) throw std::runtime_error("camera_matrix");
  for(auto key:{"pitch_cmd_min_deg","pitch_cmd_max_deg","pitch_cmd_max_step_deg",
                "pitch_guard_max_error_deg","yaw_offset","pitch_offset"})
    if(!std::isfinite(y[key].as<double>())) throw std::runtime_error(key);
  if(y["pitch_cmd_max_step_deg"].as<double>()<=0 || y["pitch_guard_max_error_deg"].as<double>()<=0)
    throw std::runtime_error("invalid pitch guard");
  if(s.commissioned && (y["serial_number"].as<std::string>().empty() ||
     y["com_port"].as<std::string>().empty() || (k[0]==1440 && k[4]==1440) ||
     !y["pitch_guard_enabled"].as<bool>() ||
     !(y["pitch_cmd_min_deg"].as<double>() < y["pitch_cmd_max_deg"].as<double>())))
    throw std::runtime_error("commissioning requires serial number, UART, calibration and pitch limits");
  return s;
}

int run(const std::string& path) {
  tools::Exiter exiter;
  YAML::Node y;
  Settings cfg;
  std::string port;
  bool use_shared=false;
  try {
    y=YAML::LoadFile(path);
    port=y["com_port"].as<std::string>();
    use_shared=y["use_shared_feed"] ? y["use_shared_feed"].as<bool>() : false;
    cfg=settings(y);
    if(y["enable_viz"].as<bool>() && !std::getenv("DISPLAY") && !std::getenv("WAYLAND_DISPLAY"))
      throw std::runtime_error("enable_viz requires a desktop");
  } catch(const std::exception& e) {
    std::cerr<<"RM27 configuration fault (bit4) "<<path<<": "<<e.what()<<'\n';
    if(!port.empty()) {
      State disabled(Settings{});
      Link status(disabled,port);
      std::this_thread::sleep_for(std::chrono::milliseconds(150));
    }
    return 1;
  }
  auto log=tools::logger();
  if(!cfg.commissioned) log->warn("Bench mode: all command outputs inhibited");
  State state(cfg);
  std::unique_ptr<desktop::Reader> reader;
  if(use_shared) reader=std::make_unique<desktop::Reader>(true);  // image + paired pose
  Link link(state,port,use_shared);  // write-only when sharing the feed's serial RX
  Frame frame;
  bool reset=false;
  std::atomic<unsigned> captures{0};
  // 手动敌方颜色（下位机无回传时作为回退）：auto / red / blue
  std::string manual_color=y["enemy_color"] ? y["enemy_color"].as<std::string>() : "auto";
  auto_aim::PipelineHooks hooks;
  if(use_shared) {
    hooks.get_image=[&](cv::Mat& image,Clock::time_point& t) {
      reader->read(image,t);
      if(!image.empty() && (reader->pose.status & rm27::status_mask))
        state.receive(reader->pose,ms(t));
      return !image.empty();
    };
  }
  hooks.accept_image=[&](const cv::Mat& image,Clock::time_point t) {
    bool wrong=image.cols!=1440 || image.rows!=1080;
    state.fault(Config,wrong);
    if(!wrong) { state.fault(Camera,false); state.capture(ms(t)); ++captures; }
    return !wrong;
  };
  hooks.on_no_camera_frame=[&]{ state.fault(Camera,true); };
  hooks.on_inference=[&](bool ok){state.fault(Inference,!ok);};
  hooks.get_imu=[&](Clock::time_point t)->Eigen::Quaterniond {
    Frame current=state.begin(ms(t),ms());
    reset=frame.generation!=current.generation || current.pose.usable()!=frame.pose.usable();
    frame=current;
    if(!frame.pose.pose_ok()) return Eigen::Quaterniond::Identity();
    return orientation(frame.pose);
  };
  hooks.reset_tracking=[&]{ return reset; };
  hooks.get_bullet_speed=[&]{return frame.pose.usable() ? double(frame.pose.speed) : 0.0;};
  auto resolve_enemy=[&]() -> std::string {
    if(frame.pose.color==1) return "red";
    if(frame.pose.color==2) return "blue";
    if(manual_color=="red" || manual_color=="blue") return manual_color;
    return "";
  };
  hooks.filter_armors=[&,resolve_enemy](std::list<auto_aim::Armor>& armors) {
    auto enemy=resolve_enemy();
    if(enemy=="red" || enemy=="blue")
      auto_aim::AutoAimPipeline::filter_armors_by_color(armors,enemy);
    else if(cfg.commissioned)
      armors.clear();
  };
  hooks.get_color_labels=[&,resolve_enemy] {
    auto enemy=resolve_enemy();
    if(enemy.empty()) enemy="unknown";
    return std::make_pair(std::string("-"),enemy);
  };
  auto report=Clock::now();
  hooks.on_frame_done=[&](const auto_aim::PipelineFrameContext& ctx) {
    const auto& c=ctx.command;
    bool confirmed=ctx.tracker_state=="tracking" && !ctx.armors.empty();
    state.finish(frame,float(c.yaw*deg),float(c.pitch*deg),c.control && confirmed,c.shoot);
    if(Clock::now()>=report) {
      log->info("RM27 fps={:.1f} frame_age_ms={} mode={} fault={}",ctx.fps,
                ms()-frame.stamp,unsigned(frame.pose.mode),unsigned(state.snapshot(ms()).fault));
      report=Clock::now()+std::chrono::seconds(2);
    }
  };
  if(y["enable_viz"].as<bool>()) {
    hooks.on_viz_frame=[&,last=Clock::now(),stats=std::string{}](const cv::Mat& img,cv::Mat& overlay) mutable {
      const auto now=Clock::now();
      const double seconds=std::chrono::duration<double>(now-last).count();
      if(seconds>=1) {
        stats=fmt::format("Camera {:.1f} fps  {}",captures.exchange(0)/seconds,board_load());
        last=now;
      }
      const auto out=state.snapshot(ms(now));
      tools::draw_text(overlay,stats,{10,overlay.rows-68},{0,255,255},0.65);
      tools::draw_text(overlay,fmt::format("UART RX {} TX {}  fault 0x{:02X}  valid {} advice {}",
        link.received(),link.sent(),unsigned(out.fault),out.valid,out.advice),
        {10,overlay.rows-40},{0,255,255},0.65);
      if(!img.empty()) cv::imshow("RM27 raw",img);
      cv::imshow("RM27",overlay);
      int key=cv::waitKey(1);
      if(key==27 || key=='q' || key=='Q') exiter.request_exit();
    };
  }
  try {
    auto_aim::AutoAimPipeline pipeline(path,"hero_profile",std::move(hooks));
    pipeline.set_control_enabled(cfg.commissioned);
    pipeline.run(exiter);
  } catch(const std::exception& e) {
    state.fault(dynamic_cast<const YAML::Exception*>(&e) ? Config : Inference,true);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    throw;
  }
  return 0;
}
} // namespace

int main(int argc,char** argv) {
  try { return run(argc>1?argv[1]:"configs/hero.yaml"); }
  catch(const std::exception& e) { std::cerr<<"RM27: "<<e.what()<<'\n'; return 1; }
}
