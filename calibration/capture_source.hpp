#pragma once
#include "desktop_feed.hpp"
#include "capture_guard.hpp"
#include "io/camera.hpp"
#include <memory>

namespace desktop {
// Existing CLI users can still supply their own camera/serial configuration.
// The desktop launchers always select the shared service, with no fallback.
class Capture {
  std::unique_ptr<Reader> reader;
  rm27::State state{rm27::Settings{}};
  std::unique_ptr<rm27::Link> link;
  std::unique_ptr<io::Camera> camera;
 public:
  rm27::Feedback pose{};
  unsigned frame_epoch=0;
  Capture(const std::string& config,const std::string& port,bool imu){
    if(std::getenv("RM27_FEED_DIR")){
      reader=std::make_unique<Reader>(imu);
    }else{
      if(imu) link=std::make_unique<rm27::Link>(state,port);
      camera=std::make_unique<io::Camera>(config);
    }
  }
  unsigned epoch() const {
    return reader ? reader->epoch() : calibration::timeline.epoch.load();
  }
  void read(cv::Mat& img,rm27::Clock::time_point& t){
    if(reader){
      reader->read(img,t);
      frame_epoch=reader->frame_epoch;
      pose=reader->pose;
    }else{
      camera->read(img,t);
      frame_epoch=epoch();
      pose=img.empty()?rm27::Feedback{}:state.begin(rm27::ms(t),rm27::ms()).pose;
    }
  }
};
}
