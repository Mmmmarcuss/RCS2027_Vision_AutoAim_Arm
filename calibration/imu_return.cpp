#include "capture_source.hpp"
#include "return_check.hpp"
#include "pattern.hpp"
#include "io/camera.hpp"
#include "io/rm27/link.hpp"
#include "tools/exiter.hpp"
#include <opencv2/freetype.hpp>
#include <filesystem>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <ctime>
#include <stdexcept>

namespace fs = std::filesystem;
using namespace recenter;
namespace {
const std::string window = "RM27 | IMU Return";
const cv::Scalar mint(169,228,74), gold(65,203,255), white(246,244,237), muted(183,166,141);
cv::Ptr<cv::freetype::FreeType2> font;

Points detect(const cv::Mat& image, const YAML::Node& cfg, bool retry) {
  cv::Mat gray, half;
  cv::cvtColor(image,gray,cv::COLOR_BGR2GRAY);
  cv::resize(gray,half,{},.5,.5,cv::INTER_AREA);
  Points p;
  if (find_pattern(half,cfg,p)) {
    for (auto& v : p) v = v*2.f + cv::Point2f(.5f,.5f);
  } else if (!retry || !find_pattern(gray,cfg,p)) {
    return {};
  }
  if (p.size()!=corners) return {};
  // All saved coordinates and thresholds use native camera pixels.
  int w = std::clamp(int(cv::norm(p[1]-p[0])*.28),2,7);
  cv::cornerSubPix(gray,p,{w,w},{-1,-1},{cv::TermCriteria::EPS|cv::TermCriteria::COUNT,25,.01});
  return p;
}

struct History {
  fs::path path;
  std::ofstream csv;
  void begin(const Sample& s, const cv::Mat& img, const fs::path& root="logs/imu-return") {
    auto now = std::time(nullptr);
    char name[48];
    std::strftime(name,sizeof name,"%Y%m%d-%H%M%S",std::localtime(&now));
    fs::create_directories(root);
    path = root / name;
    for (int i=1; !fs::create_directory(path); ++i)
      path = root / (name + std::string("-") + std::to_string(i));
    if (csv.is_open()) csv.close();
    csv.exceptions(std::ios::badbit | std::ios::failbit);
    csv.open(path/"results.csv");
    csv << "id,elapsed_ms,seq,stamp_ms,yaw_deg,pitch_up_deg,roll_deg,rms_px,dx_px,dy_px,"
           "delta_yaw_deg,delta_pitch_up_deg,delta_roll_deg\n";
    save(0,s,{},0,img);
  }
  void save(int id, const Sample& s, Difference d, unsigned elapsed, const cv::Mat& img) {
    auto stem = (path/cv::format("%03d",id)).string();
    if (!cv::imwrite(stem+".png",img)) throw std::runtime_error("Cannot save image");
    std::ofstream pts;
    pts.exceptions(std::ios::badbit | std::ios::failbit);
    pts.open(stem+".csv");
    pts << "x_px,y_px\n" << std::setprecision(9);
    for (auto p:s.points) pts << p.x << ',' << p.y << '\n';
    pts.close();
    auto f = s.pose;
    csv << std::setprecision(9) << id << ',' << elapsed << ',' << f.seq << ',' << f.stamp
        << ',' << f.yaw << ',' << -f.pitch << ',' << f.roll
        << ',' << d.rms << ',' << d.dx << ',' << d.dy << ',' << d.yaw
        << ',' << d.pitch << ',' << d.roll << std::endl;
  }
};

cv::Mat draw(const cv::Mat& img, const Check& c, const Sample& s, bool camera_ok) {
  cv::Mat out(870,960,CV_8UC3,cv::Scalar(34,25,17));
  auto text=[&](int x,int y,const std::string& str,cv::Scalar color,int size=18) {
    font->putText(out,str,{x,y},size,color,-1,cv::LINE_AA,true);
  };
  const int top = 112;
  cv::Mat preview = out(cv::Rect(0,top,960,720));
  if (camera_ok) cv::resize(img,preview,preview.size(),0,0,cv::INTER_AREA);
  auto marker=[&](cv::Point2f p){
    return cv::Point(cvRound((p.x+.5)*960/img.cols-.5),cvRound((p.y+.5)*720/img.rows-.5));
  };
  if (camera_ok && c.ref) for(auto p:c.ref->points)
    cv::circle(preview,marker(p),5,gold,1,cv::LINE_AA);
  for(auto p:s.points) cv::circle(preview,marker(p),2,mint,-1,cv::LINE_AA);
  std::string note;
  if (!camera_ok) note="等待相机画面，请检查相机连接和占用";
  else if (!s.pose.pose_ok()) note="等待有效 IMU，请检查供电和串口";
  else if (c.interrupted) note="数据中断或时间重置，请按空格重设基准";
  else if (s.points.empty()) note="请让整块棋盘格进入画面";
  else if (!c.ref) note="保持静止，按空格设定基准";
  else if (c.consecutive) note="已对齐，请保持静止";
  else if (c.away) note="请回中，将绿点对准黄圈";
  else if (c.count) note="回中成功，已保存。转动云台开始下一次";
  else note="已设基准，转动云台使偏差达到 20 px";
  text(16,31,"IMU 回中测试",white,22);
  text(205,31,note,s.valid()?mint:gold,20);
  text(778,31,cv::format("已记录  %u 次",c.count),white,20);
  text(16,66,cv::format("角点  %d / 88",int(s.points.size())),s.points.empty()?gold:mint);
  if (c.diff) {
    auto d=*c.diff;
    // Show mean image displacement, never use the centroid alone for acceptance.
    if (d.rms < departure) {
      const int x=marker(c.ref->points[corners/2]).x < 480 ? 846 : 114;
      const int y=top+596;
      const cv::Point center(x,y);
      cv::rectangle(out,{x-96,y-96,192,198},cv::Scalar(34,25,17),-1);
      cv::line(out,{x-78,y},{x+78,y},muted,1,cv::LINE_AA);
      cv::line(out,{x,y-78},{x,y+78},muted,1,cv::LINE_AA);
      cv::circle(out,center,cvRound(8*tolerance),gold,2,cv::LINE_AA);
      double scale=std::min(8.,74./std::max(.01,std::hypot(d.dx,d.dy)));
      cv::circle(out,center+cv::Point(cvRound(scale*d.dx),cvRound(scale*d.dy)),5,mint,-1,cv::LINE_AA);
      text(x-69,y+93,"平均偏移   /   2 px 圈",white,14);
    }
    text(170,66,cv::format("RMS  %.2f px    水平 %+.1f    垂直 %+.1f",d.rms,d.dx,d.dy),
         d.rms<tolerance?mint:white);
    text(590,66,cv::format("差值  Y %+.2f°    P %+.2f°    R %+.2f°",d.yaw,d.pitch,d.roll),white);
  } else if (s.pose.pose_ok()) {
    text(170,66,cv::format("当前姿态    Yaw %+.2f°    Pitch %+.2f°    Roll %+.2f°",
                             s.pose.yaw,-s.pose.pitch,s.pose.roll),white);
  }
  text(16,98,"黄圈  基准",gold,16);
  text(122,98,"绿点  当前",mint,16);
  if (c.last) {
    auto d=*c.last;
    text(248,98,cv::format("上次回中   %.2f px     Yaw %+.3f°     Pitch %+.3f°     Roll %+.3f°",
                            d.rms,d.yaw,d.pitch,d.roll),muted,17);
  } else text(248,98,"偏差小于 2 px 并稳定 0.5 秒后自动记录，角度差不影响保存",muted,16);
  text(16,858,"空格  设定基准     R  清除基准     H  查看历史     Q  退出",white,17);
  text(715,858,"只读模式   /   原图像素",muted,16);
  return out;
}

void verify(bool pass,const char* what) {
  if (!pass) throw std::runtime_error(what);
}
void self_test(const YAML::Node& cfg, const char* image) {
  auto img=cv::imread(image);
  verify(!img.empty(),"test image unavailable");
  auto t=rm27::ms();
  Sample s{detect(img,cfg,true),{},100,0};
  std::cout<<"corners "<<s.points.size()<<", detection "<<rm27::ms()-t<<" ms\n";
  s.pose.status=1; s.pose.yaw=179.8f;
  Check c;
  verify(c.start(s),"missing board");
  auto step=[&](double dx,unsigned dt=125) {
    s.time+=dt;
    s.pose.stamp+=dt;
    s.points=c.ref->points;
    std::reverse(s.points.begin(),s.points.end());
    for(auto& p:s.points) p.x+=dx;
    return c.update(s);
  };
  for(int i=0;i<8;++i) verify(!step(0),"false return at rest");
  step(45);
  verify(c.away,"departure");
  for(int i=0;i<8;++i) verify(!step(2.1),"above threshold");
  for(int i=0;i<4;++i) verify(!step(1),"early event");
  s.pose.status=0;
  verify(!step(1) && !c.consecutive,"invalid IMU");
  s.pose.status=1; s.pose.yaw=-179.1f; s.pose.pitch=1.2f;
  for(int i=0;i<4;++i) verify(!step(1),"hold restarted");
  verify(step(1) && std::abs(c.last->yaw-1.1)<.001 && c.last->pitch<0,"wrapped angle");
  History h;
  h.begin(*c.ref,img,"build/imu-return-selftest");
  h.save(c.count,s,*c.last,s.time-c.ref->time,img);
  verify(fs::file_size(h.path/"001.png")>0 && fs::file_size(h.path/"001.csv")>0,"save");
  std::cout<<"Test history "<<h.path<<'\n';
  verify(cv::imwrite("build/imu-return-check.jpg",draw(img,c,s,true)),"render");
  for(int i=0;i<8;++i) verify(!step(.1),"duplicate return");
  step(40);
  s.points.clear(); c.update(s);
  verify(!c.diff && !c.consecutive,"board lost");
  ++s.epoch;
  verify(!step(0) && !c.ref,"reset");
  std::cout<<"IMU return self-test passed\n";
}
} // namespace

int main(int argc,char** argv) try {
  if (argc!=3 && argc!=5) throw std::runtime_error("usage: imu_return config font [--self-test image]");
  cv::setNumThreads(3);
  auto cfg=YAML::LoadFile(argv[1]);
  verify(cfg["pattern_type"].as<std::string>()=="chessboard" &&
         cfg["pattern_cols"].as<int>()==11 && cfg["pattern_rows"].as<int>()==8,"expected 11x8 chessboard");
  font=cv::freetype::createFreeType2();
  font->loadFontData(argv[2],0);
  if (argc==5) {
    verify(std::string(argv[3])=="--self-test","unknown option");
    self_test(cfg,argv[4]);
    return 0;
  }
  tools::Exiter exiter;
  Check c;
  History history;
  // Complete HighGUI's first-use initialization before the camera SDK
  // starts enumerating devices in its own thread.
  std::cerr<<"Initializing preview\n";
  cv::namedWindow(window,cv::WINDOW_AUTOSIZE);
  cv::imshow(window,draw({},c,Sample{},false));
  cv::waitKey(1);
  std::cerr<<"Preview ready, opening devices\n";
  desktop::Capture camera(argv[1],cfg["com_port"].as<std::string>(),true);
  unsigned next_retry=0, last_good=0, last_frame=0;
  bool seen_image=false, seen_pose=false, seen_board=false;
  while (!exiter.exit()) {
    cv::Mat img;
    rm27::Clock::time_point time;
    camera.read(img,time);
    unsigned now=rm27::ms(), t=rm27::ms(time);
    // The SDK queue may retain one old frame while detection is running.
    bool ok=!img.empty() && now-t<=60;
    if (!ok && now-last_frame<350) continue;
    Sample s{{},{},t,camera.frame_epoch};
    if (ok) {
      last_frame=now;
      s.pose=camera.pose;
      if (!seen_image) {
        std::cerr<<"First image "<<img.cols<<"x"<<img.rows<<'\n';
        seen_image=true;
      }
      bool retry=now>=next_retry;
      s.points=detect(img,cfg,retry);
      if (retry && s.points.empty()) next_retry=now+900;
      if (s.epoch!=camera.epoch()) {
        s.epoch=camera.epoch();
        s.pose={};
      }
      if (!seen_pose && s.pose.pose_ok()) {
        std::cerr<<"First synchronized pose, stamp_ms="<<s.pose.stamp<<'\n';
        seen_pose=true;
      }
      if (!seen_board && s.valid()) {
        std::cerr<<"Ready for reference: "<<s.points.size()<<" corners and valid pose\n";
        seen_board=true;
      }
    }
    if (s.pose.pose_ok()) last_good=now;
    if (c.ref && now-last_good>1000) {
      c=Check{};
      c.interrupted=true;
    }
    if (c.update(s)) history.save(c.count,s,*c.last,t-c.ref->time,img);
    cv::imshow(window,draw(img,c,s,ok));
    int key=cv::waitKey(1);
    if (key=='q'||key=='Q'||key==27||cv::getWindowProperty(window,cv::WND_PROP_VISIBLE)==0) break;
    if (key=='r'||key=='R') c=Check{};
    if (key==' ' && !c.ref && s.epoch==camera.epoch() && c.start(s))
      history.begin(s,img);
    if (key=='h'||key=='H') {
      fs::create_directories("logs/imu-return");
      std::system("xdg-open logs/imu-return 8>&- >/dev/null 2>&1 &");
    }
  }
  return 0;
} catch(const std::exception& e) {
  std::cerr<<e.what()<<'\n';
  return 1;
}
