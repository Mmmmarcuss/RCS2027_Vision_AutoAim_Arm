#include "desktop_feed.hpp"
#include "io/camera.hpp"
#include <termios.h>
#include <signal.h>
#include <iostream>
#include <map>
#include <memory>
#include <sys/stat.h>
#include <yaml-cpp/yaml.h>
using namespace desktop;
using namespace rm27;
using namespace std::chrono_literals;
namespace {
volatile sig_atomic_t stopping=0;
std::atomic<bool> want_camera{false},done{false};
State state(Settings{});
Ring* ring;
int file;
void camera_loop(std::string config,bool simulate){
  std::unique_ptr<io::Camera> camera;
  while(!done){
    if(!want_camera){ camera.reset(); usleep(50000); continue; }
    cv::Mat img;
    auto t=Clock::now();
    if(simulate){
      usleep(20000); t=Clock::now();
      img=cv::Mat(480,640,CV_8UC3,cv::Scalar(latest(ring)%256,42,99));
    }else{
      if(!camera) camera=std::make_unique<io::Camera>(config);
      camera->read(img,t);
    }
    if(img.empty() || img.total()*img.elemSize()>capacity) continue;
    auto n=latest(ring)+1;
    int slot=n%slots;
    SlotLock guard(file,slot,F_WRLCK);
    if(!guard.held) continue;
    auto& f=ring->frames[slot];
    f.epoch=generation(ring);
    f.pose=state.begin(ms(t),ms()).pose;
    f.rows=img.rows; f.cols=img.cols; f.type=img.type();
    f.ns=std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch()).count();
    cv::Mat dst(f.rows,f.cols,f.type,f.pixels);
    img.copyTo(dst);
    __atomic_store_n(&ring->latest,n,__ATOMIC_RELEASE);
  }
}
struct Serial {
  int fd=-1;
  termios saved{};
  Parser parser;
  std::optional<uint32_t> stamp;
  void reset(){
    state.disconnect();
    __atomic_add_fetch(&ring->epoch,1u,__ATOMIC_RELEASE);
    stamp.reset();
  }
  void stop(){
    if(fd<0) return;
    tcsetattr(fd,TCSANOW,&saved);
    close(fd); fd=-1; parser=Parser{}; reset();
  }
  void start(std::string port){
    if(port=="/dev/gimbal" && access(port.c_str(),F_OK))
      port="/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0";
    int f=open(port.c_str(),O_RDONLY|O_NOCTTY|O_NONBLOCK|O_CLOEXEC);
    if(f<0) return;
    if(flock(f,LOCK_EX|LOCK_NB) || tcgetattr(f,&saved)){close(f); return;}
    auto cfg=saved;
    cfmakeraw(&cfg); cfg.c_cflag &= ~(CSTOPB|CRTSCTS);
    cfg.c_cflag |= CLOCAL|CREAD; cfsetspeed(&cfg,B460800);
    if(tcsetattr(f,TCSANOW,&cfg)){close(f);return;}
    tcflush(f,TCIFLUSH); fd=f;
    std::cerr<<"UART connected "<<port<<std::endl;
  }
  void receive(Byte* buf,int n){
    parser.feed(buf,n,[&](Feedback f){
      if(stamp && uint32_t(f.stamp-*stamp)>=0x80000000u) reset();
      stamp=f.stamp;
      state.receive(f,ms());
    });
  }
};
}
int main(int argc,char** argv){
  if(argc!=2) return 2;
  umask(0077);
  int lock=open(path("lock").c_str(),O_CREAT|O_RDWR|O_CLOEXEC,0600);
  if(lock<0 || flock(lock,LOCK_EX|LOCK_NB)) return 1;
  auto port=YAML::LoadFile(argv[1])["com_port"].as<std::string>();
  bool simulate=getenv("RM27_SIM_CAMERA")!=nullptr;
  auto addr=address();
  unlink(addr.sun_path);
  unlink(path("frames").c_str());
  file=open(path("frames").c_str(),O_RDWR|O_CREAT|O_EXCL|O_CLOEXEC,0600);
  if(file<0 || posix_fallocate(file,0,sizeof(Ring))) return 2;
  ring=(Ring*)mmap(nullptr,sizeof(Ring),PROT_READ|PROT_WRITE,MAP_SHARED,file,0);
  if(ring==MAP_FAILED) return 2;
  new(ring) Ring{};
  int server=socket(AF_UNIX,SOCK_SEQPACKET|SOCK_NONBLOCK|SOCK_CLOEXEC,0);
  if(bind(server,(sockaddr*)&addr,sizeof addr) || listen(server,16)) return 2;
  for(int sig:{SIGTERM,SIGINT}) signal(sig,[](int){stopping=1;});
  std::thread worker(camera_loop,argv[1],simulate);
  Serial uart;
  std::map<int,char> clients;
  auto idle=Clock::now(),retry=idle;
  while(!stopping){
    std::vector<pollfd> pollers{{server,POLLIN,0},{uart.fd,POLLIN,0}};
    for(auto [fd,role]:clients) pollers.push_back({fd,POLLIN,0});
    if(poll(pollers.data(),pollers.size(),50)<0) continue;
    if(pollers[0].revents&POLLIN){
      int fd=accept4(server,nullptr,nullptr,SOCK_CLOEXEC|SOCK_NONBLOCK);
      if(fd>=0) clients.emplace(fd,0);
    }
    for(size_t i=2;i<pollers.size();++i){
      auto [fd,events,revents]=pollers[i];
      if(!revents) continue;
      char role=0;
      if(!clients[fd] && recv(fd,&role,1,0)==1 &&
         (role=='B'||role=='C'||role=='I') && send(fd,"1",1,MSG_NOSIGNAL)==1)
        clients[fd]=role;
      else { clients.erase(fd);close(fd); }
    }
    bool images=false,imu=false;
    for(auto [fd,r]:clients){
      images|=r=='C'||r=='B'; imu|=r=='I'||r=='B';
    }
    want_camera=images;
    auto now=Clock::now();
    if(!clients.empty()) idle=now;
    if(now-idle>8s) break;
    if(!imu || (pollers[1].revents&(POLLERR|POLLHUP|POLLNVAL))) uart.stop();
    else if(uart.fd<0 && now>=retry){ uart.start(port); retry=now+500ms; }
    else if(uart.fd>=0 && (pollers[1].revents&POLLIN)){
      Byte buf[1024]; int n=read(uart.fd,buf,sizeof buf);
      if(n<=0){if(!n || errno!=EAGAIN) uart.stop();continue;}
      uart.receive(buf,n);
      // Never block the receiver for a slow monitor.
      for(auto [fd,r]:clients) if(r=='I' && send(fd,buf,n,MSG_NOSIGNAL)<0)
        shutdown(fd,SHUT_RDWR);
    }
  }
  close(server); unlink(addr.sun_path);
  uart.stop(); done=true; worker.join();
  unlink(path("frames").c_str());
}
