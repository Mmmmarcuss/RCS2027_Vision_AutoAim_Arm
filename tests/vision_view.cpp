#include "calibration/desktop_feed.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include <opencv2/opencv.hpp>
#include <iostream>

// Display only. No serial connection, pose subscription or command generation.
struct Labels {
  std::map<int,cv::Rect> previous;
  int next=1;
  void draw(cv::Mat& img,const std::list<auto_aim::Armor>& detections,bool track){
    std::map<int,cv::Rect> current;
    for(const auto& item:detections){
      const cv::Rect box=item.box & cv::Rect(0,0,img.cols,img.rows);
      if(box.empty()) continue;
      std::string text=cv::format("%.0f%%",item.confidence*100);
      if(track){
        int id=0;
        double best=.25;
        for(auto& [label,old]:previous){
          double overlap=1.-cv::jaccardDistance(old,box);
          if(overlap>best){best=overlap; id=label;}
        }
        if(!id) id=next++;
        previous.erase(id);
        current[id]=box;
        text="#"+std::to_string(id)+"  "+text;
      }
      cv::rectangle(img,box,{80,230,150},2);
      cv::putText(img,text,{box.x,std::max(22,box.y-6)},0,.65,{80,230,150},2);
    }
    previous.swap(current);
  }
};
int main(int argc,char** argv) try {
  std::string mode=argc==2?argv[1]:"";
  if(mode!="detect" && mode!="track" && mode!="--test") return 2;
  auto_aim::YOLO model("configs/hero.yaml",false);
  Labels labels;
  if(mode=="--test"){
    cv::Mat image=cv::Mat::zeros(1080,1440,CV_8UC3);
    model.detect(image);
    std::list<auto_aim::Armor> sample;
    sample.emplace_back(0,.9f,cv::Rect(80,60,90,40),
      std::vector<cv::Point2f>{{80,60},{170,60},{170,100},{80,100}});
    labels.draw(image,sample,false);
    if(!labels.previous.empty()) return 3;
    labels.draw(image,sample,true);
    sample.front().box.x+=3;
    labels.draw(image,sample,true);
    if(labels.next!=2 || !labels.previous.count(1)) return 4;
    std::cout<<"RKNN and read-only overlays passed\n";
    return 0;
  }
  desktop::Reader camera(false);
  const char* title="RM27 | Vision preview";
  cv::namedWindow(title,cv::WINDOW_NORMAL);
  cv::resizeWindow(title,960,720);
  while(true){
    cv::Mat img;
    rm27::Clock::time_point t;
    camera.read(img,t);
    if(img.empty()){
      labels.previous.clear();
      img=cv::Mat::zeros(480,640,CV_8UC3);
      cv::putText(img,"Waiting for camera...",{60,240},0,1,{255,255,255},2);
    }else{
      auto boxes=model.detect(img);
      labels.draw(img,boxes,mode=="track");
      cv::rectangle(img,{0,0,460,42},{30,30,30},-1);
      cv::putText(img,mode=="track"?"READ ONLY   |   Detect + Track":"READ ONLY   |   Detect",
                  {12,29},0,.8,{255,255,255},2);
    }
    cv::imshow(title,img);
    int k=cv::waitKey(1);
    if(k=='q'||k=='Q'||k==27||cv::getWindowProperty(title,cv::WND_PROP_VISIBLE)==0) break;
  }
  return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 1;}
