#include "calibration/desktop_feed.hpp"
#include <iostream>
int main(int argc,char** argv){
  desktop::Reader camera(argc==1);
  for(int i=0;i<140;i++){
    cv::Mat image;
    rm27::Clock::time_point t;
    camera.read(image,t);
    if(image.empty()) continue;
    cv::Mat channel;
    cv::extractChannel(image,channel,0);
    double a,b;
    cv::minMaxLoc(channel,&a,&b);
    if(a!=b || image.at<cv::Vec3b>(0,0)[1]!=42) return 2;
    std::cout<<t.time_since_epoch().count()<<" "<<a<<" "<<camera.frame_epoch<<" "
             <<camera.pose.stamp<<" "<<camera.pose.pose_ok()<<std::endl;
    if(argc>1) usleep(50000);
  }
}
