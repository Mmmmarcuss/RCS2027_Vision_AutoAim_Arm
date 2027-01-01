#include "io/command.hpp"
#include "io/rm27/state.hpp"
#include <iostream>
#include <string>
namespace Eigen { using Vector3d=std::array<double,3>; }
namespace tools {
#include "limits.inc"
struct Log { template<class... T> void warn(T...){ } };
Log* logger(){static Log log; return &log;}
}
struct AutoAimPipeline {
  struct Tracker { int state(){return 0;} } tracker_;
  bool pitch_guard_enabled_=true,last_pitch_cmd_valid_=false;
  double pitch_cmd_min_rad_=-.2,pitch_cmd_max_rad_=.3;
  double pitch_guard_max_error_deg_=5,pitch_guard_max_error_rad_=5/57.3;
  double pitch_cmd_max_step_rad_=1.5/57.3,last_pitch_cmd_=0;
  int pitch_guard_log_counter_=0;
  void apply_pitch_guard(io::Command&,const Eigen::Vector3d&);
  double run(double request,double actual) {
    io::Command c{true,false,0,request};
    apply_pitch_guard(c,{0,actual,0});
    return c.pitch;
  }
};
#include "guard.inc"
#define CHECK(x) do { if (!(x)) { std::cerr << __LINE__ << " failed: " #x "\n"; return 1; } } while(0)
int main(int argc,char** argv) {
  if(argc!=2) return 2;
  using namespace rm27;
  std::string name=argv[1];
  AutoAimPipeline p;
  if(name=="normal") {
    CHECK(p.run(.02,0)==.02);
    CHECK(std::abs(AutoAimPipeline{}.run(.25,0)-5/57.3)<1e-9);
  } else if(name=="boundaries" || name=="outside") {
    for(double limit:{-.2,.3}) {
      double x=name=="outside"?limit*1.1:limit;
      CHECK(AutoAimPipeline{}.run(x,limit)==limit);
    }
  } else if(name=="step") {
    for(double sign:{-1.,1.}) {
      AutoAimPipeline g;
      CHECK(g.run(0,0)==0);
      CHECK(std::abs(g.run(sign*.15,0)-sign*1.5/57.3)<1e-9);
    }
  } else if(name=="invalid_output") {
    for(float v:{NAN,INFINITY,-INFINITY}) {
      auto packet=encode(1,{0,0,v,true,false,0});
      CHECK(!packet[20] && !packet[21] && packet[22] && f32(&packet[16])==0);
    }
  } else if(name=="interrupted" || name=="invalid_sensor") {
    Settings cfg; cfg.commissioned=true;
    State state(cfg);
    Feedback f{5,10,0,1,0,15,1,1,3,0};
    CHECK(state.receive(f,100));
    state.capture(100);
    auto frame=state.begin(100,100);
    state.finish(frame,0,1,true,false);
    CHECK(state.snapshot(100).valid);
    if(name=="invalid_sensor") {
      f.pitch=NAN; ++f.seq; ++f.stamp;
      CHECK(state.receive(f,105));
    } else state.disconnect();
    state.finish(frame,0,1,true,false);
    auto o=state.snapshot(106);
    CHECK(!o.valid && !o.advice && o.pitch==0 && (o.fault&Pose));
  } else return 2;
}
