#include "capture_source.hpp"
#include <charconv>
#include "pattern.hpp"
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <yaml-cpp/yaml.h>
#include "io/camera.hpp"
#include "io/rm27/link.hpp"
#include "io/rm27/rotation.hpp"
#include "tools/exiter.hpp"

int main(int argc,char** argv) {
  using namespace rm27;
  namespace fs=std::filesystem;
  const std::string config=argc>1?argv[1]:"configs/hero.yaml";
  const auto y=YAML::LoadFile(config);
  const bool intrinsic=argc>2 && std::string(argv[2])=="intrinsic";
  fs::path dir=intrinsic?"assets/img_with_q/intrinsic":"assets/img_with_q/handeye";
  const auto root=dir;
  int group=1, total=0, saved=0;
  fs::create_directories(root);
  if(!intrinsic) {
    for(const auto& entry:fs::directory_iterator(root)) {
      auto name=entry.path().filename().string();
      if(!entry.is_directory() || name.rfind("group_",0)!=0 || fs::is_empty(entry)) continue;
      int n=0;
      const char *end=name.data()+name.size();
      auto parsed=std::from_chars(name.data()+6,end,n);
      if(parsed.ec!=std::errc{} || parsed.ptr!=end || n<=0) continue;
      group=std::max(group,n+1);
      for(const auto& file:fs::directory_iterator(entry)) {
        auto q=file.path();
        if(q.extension()==".jpg" && fs::is_regular_file(q.replace_extension(".txt"))) ++total;
      }
    }
  }
  auto select_group=[&] {
    if(!intrinsic) dir=root/cv::format("group_%02d",group);
    fs::create_directories(dir);
    saved=0;
  };
  select_group();
  if(intrinsic) for(const auto& f:fs::directory_iterator(dir))
    if(f.path().extension()==".jpg") ++total;
  unsigned start_epoch=0;
  cv::Point2f first_center;
  float first_yaw=0;
  std::string drift;
  int i=1;
  std::string note=intrinsic?"Move board between shots":"Fix board within group; move gimbal only";
  tools::Exiter exiter;
  desktop::Capture camera(config,intrinsic?"":y["com_port"].as<std::string>(),!intrinsic);
  std::cout<<"Space: save  q: exit\n";
  while(!exiter.exit()) {
    cv::Mat img;
    Clock::time_point t;
    camera.read(img,t);
    if(img.empty()) {
      cv::Mat blank=cv::Mat::zeros(480,640,CV_8UC3);
      cv::putText(blank,"Waiting for camera...",{50,200},0,1,{255,255,255},2);
      cv::imshow("RM27 calibration",blank);
      int k=cv::waitKey(1);
      if(k=='q'||k=='Q'||k==27||cv::getWindowProperty("RM27 calibration",cv::WND_PROP_VISIBLE)==0) break;
      continue;
    }
    const auto epoch=camera.frame_epoch;
    const bool reset=!intrinsic && saved && epoch!=start_epoch;
    auto pose=camera.pose;
    cv::Mat preview;
    cv::resize(img,preview,{1040,780});
    cv::Mat view;
    cv::copyMakeBorder(preview,view,132,0,0,0,cv::BORDER_CONSTANT,cv::Scalar(32,27,23));
    auto line=[&](int row,const std::string& text,cv::Scalar color){
      cv::putText(view,text,{14,row},cv::FONT_HERSHEY_SIMPLEX,0.63,color,1,cv::LINE_AA);
    };
    line(26,(intrinsic?std::string("Intrinsic"):cv::format("Group %02d",group))+
            cv::format("   Saved %d   Total %d",saved,total),{255,235,190});
    if(!intrinsic) {
      if(reset) line(57,"TIMESTAMP RESET - group locked, press N to restart",{70,100,255});
      else if(pose.pose_ok()) line(57,cv::format("IMU OK    Yaw %.2f    Pitch %.2f    Roll %.2f",pose.yaw,-pose.pitch,pose.roll),{149,238,103});
      else line(57,"NO FRESH IMU - check power, serial and timing",{76,145,255});
    }
    line(88,std::string(intrinsic?"Space: save   Q: finish    ":"Space: save   N: next group   Q: finish    ")+note,{242,242,242});
    if(!intrinsic && saved>0) {
      cv::drawMarker(view,{cvRound(first_center.x*preview.cols/img.cols),
                           132+cvRound(first_center.y*preview.rows/img.rows)},
                     {0,220,255},cv::MARKER_CROSS,24,2);
      line(117,drift.empty()?"Return board center to yellow cross, press Space to check yaw":drift,
           drift.find("WARN")==0?cv::Scalar(60,100,255):cv::Scalar(150,230,230));
    }
    cv::imshow("RM27 calibration",view);
    auto key=cv::waitKey(1);
    if(key=='q' || key=='Q' || key==27 || cv::getWindowProperty("RM27 calibration",cv::WND_PROP_VISIBLE)==0) break;
    if(!intrinsic && (key=='n' || key=='N')) {
      if(!reset && saved<6) note="Need 6+ samples; aim for 20 varied poses";
      else {
        drift.clear();
        ++group;
        select_group();
        i=1;
        note="Move board once, then keep it fixed";
      }
      continue;
    }
    if(key!=' ' || reset) continue;
    if(!intrinsic && !pose.pose_ok()) {
      note="Skipped: no fresh IMU";
      std::cerr<<"Missing fresh valid IMU; skipped\n";
      continue;
    }
    std::vector<cv::Point2f> points;
    if(!find_pattern(img,y,points)) {
      note="Skipped: incomplete board";
      std::cerr<<"Incomplete calibration pattern; skipped\n";
      continue;
    }
    if(!intrinsic && camera.epoch()!=epoch) {
      note="Skipped: clock reset during capture";
      continue;
    }
    while(fs::exists(dir/(std::to_string(i)+".jpg")) || fs::exists(dir/(std::to_string(i)+".txt"))) ++i;
    auto base=(dir/std::to_string(i)).string();
    if(!intrinsic) {
      if(fs::exists(base+".txt")) throw std::runtime_error("existing pose file");
      auto q=orientation(pose);
      std::ofstream out(base+".txt");
      out<<std::setprecision(17)<<q.w()<<' '<<q.x()<<' '<<q.y()<<' '<<q.z()<<'\n';
      out.close();
      if(!out) throw std::runtime_error("pose write failed");
    }
    if(!cv::imwrite(base+".jpg",img)) throw std::runtime_error("image write failed");
    if(!intrinsic) {
      cv::Point2f center{};
      for(const auto& pt:points) center+=pt;
      center*=1.f/points.size();
      if(!saved) {
        start_epoch=epoch;
        first_yaw=pose.yaw;
        first_center=center;
      }
      const double distance=cv::norm(center-first_center);
      const double delta=std::remainder(double(pose.yaw)-first_yaw,360.);
      const bool check=saved>=5 && distance<=12;
      if(check) drift=cv::format("%s Return yaw difference %+.2f deg   (center offset %.1f px)",
                                 std::abs(delta)>0.5?"WARN":"OK",delta,distance);
      std::ofstream log(dir/"frames.csv",std::ios::app);
      if(!saved) log<<"id,seq,stamp_ms,yaw_deg,center_x,center_y,return_delta_deg\n";
      log<<i<<','<<pose.seq<<','<<pose.stamp<<','<<pose.yaw<<','<<center.x<<','<<center.y<<',';
      if(check) log<<delta;
      log<<'\n';
      log.close();
      if(!log) throw std::runtime_error("frame metadata write failed");
    }
    std::cout<<"saved "<<base<<"\n";
    ++i;
    ++saved;
    ++total;
    note=intrinsic?"Saved - move board":"Saved - keep board fixed, change gimbal pose";
  }
}
