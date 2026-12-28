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
  fs::create_directories(dir);
  int i=1;
  tools::Exiter exiter;
  State state(Settings{});
  Link link(state,intrinsic?"":y["com_port"].as<std::string>());
  io::Camera camera(config);
  std::cout<<"Space: save  q: exit\n";
  while(!exiter.exit()) {
    cv::Mat img;
    Clock::time_point t;
    camera.read(img,t);
    if(img.empty()) continue;
    auto pose=state.begin(ms(t),ms()).pose;
    cv::imshow("RM27 calibration",img);
    auto key=cv::waitKey(1);
    if(key=='q' || key==27) break;
    if(key!=' ') continue;
    if(!intrinsic && !pose.pose_ok()) {
      std::cerr<<"Missing fresh valid IMU; skipped\n";
      continue;
    }
    std::vector<cv::Point2f> points;
    if(!find_pattern(img,y,points)) {
      std::cerr<<"Incomplete calibration pattern; skipped\n";
      continue;
    }
    while(fs::exists(dir/(std::to_string(i)+".jpg"))) ++i;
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
    std::cout<<"saved "<<base<<"\n";
    ++i;
  }
}
