#include "desktop_feed.hpp"
#include <opencv2/opencv.hpp>
int main(){
  desktop::Reader camera(false);
  cv::namedWindow("img",cv::WINDOW_NORMAL);
  cv::resizeWindow("img",1040,780);
  while(true){
    cv::Mat img;
    rm27::Clock::time_point t;
    camera.read(img,t);
    if(img.empty()){
      img=cv::Mat::zeros(480,640,CV_8UC3);
      cv::putText(img,"Waiting for camera...",{50,200},0,1,{255,255,255},2);
    }
    cv::imshow("img",img);
    int key=cv::waitKey(1);
    if(key=='q'||key=='Q'||key==27||cv::getWindowProperty("img",cv::WND_PROP_VISIBLE)==0) break;
  }
}
