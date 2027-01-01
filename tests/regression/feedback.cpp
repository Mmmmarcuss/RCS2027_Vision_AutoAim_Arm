#include "io/rm27/state.hpp"
#include <iostream>
#include <string>
using namespace rm27;
#define CHECK(x) do { if (!(x)) { std::cerr << __LINE__ << " failed: " #x "\n"; return 1; } } while(0)

Feedback sample(uint16_t seq, uint32_t stamp) {
  return {seq,stamp,1,2,3,15,1,1,1,0};
}
bool blocked(State& s,uint32_t now) {
  auto p=encode(0,s.snapshot(now));
  return !p[20] && !p[21] && f32(&p[12])==0 && f32(&p[16])==0;
}
int main(int argc,char** argv) {
  if(argc!=2) return 2;
  std::string name=argv[1];
  Settings settings;
  settings.commissioned=true; // in-memory only, avoid masking failures with bench lock
  State s(settings);
  auto first=sample(80,10000);
  CHECK(s.receive(first,100));
  s.capture(100);
  auto frame=s.begin(100,100);
  s.finish(frame,1,2,true,false);
  CHECK(s.snapshot(100).valid);
  if(name=="speed") {
    for(float v:{13.99f,14.f,14.01f}) {
      auto f=first;
      f.speed=v;
      CHECK(f.usable()==(v>=14.f));
    }
  } else if(name=="reserved") {
    Parser parser;
    std::array<Byte,34> p{0xa5,0x5a,1,1,81,0,24,0};
    putFloat(&p[24],15);
    p[28]=1; p[29]=1;
    for(int bits=0;bits<256;++bits) {
      p[30]=Byte(bits);
      put16(&p[32],crc(p.data(),32));
      bool ok=false;
      parser.feed_raw(p.data(),p.size(),[&](Feedback f,const Byte* raw,size_t n) {
        ok=n==34 && raw[30]==bits && f.status==(bits&0x09) && f.usable()==bool(bits&1);
      });
      CHECK(ok);
    }
    // Old firmware may toggle reserved bits on both repeats and fresh samples.
    auto f=first;
    for(int bits:{3,1,5,7,1}) {
      ++f.seq;
      f.status=Byte(bits);
      if(bits==5) f.stamp+=10;
      CHECK(s.receive(f,105+f.seq-first.seq));
      auto now=s.begin(110,110);
      CHECK(now.pose.status==1 && now.generation==frame.generation && s.snapshot(110).valid);
    }
  } else if(name=="heartbeat") {
    auto f=sample(81,10000);
    f.speed=13.99f;
    CHECK(s.receive(f,105) && blocked(s,105));
    s.finish(frame,1,2,true,false);
    CHECK(blocked(s,106));
    CHECK(s.receive(sample(82,10000),110) && blocked(s,110));
  } else if(name=="raw") {
    Parser parser;
    std::array<Byte,34> p{0xa5,0x5a,1,1,81,0,24,0};
    putFloat(&p[16],12.5f);
    put16(&p[32],crc(p.data(),32));
    for(size_t split=1;split<p.size();++split) {
      int count=0;
      bool match=false;
      auto cb=[&](Feedback f,const Byte* data,size_t n){
        ++count;
        match=n==p.size() && !std::memcmp(data,p.data(),n) && f.pitch==-12.5f;
      };
      parser.feed_raw(p.data(),split,cb);
      CHECK(count==0);
      parser.feed_raw(p.data()+split,p.size()-split,cb);
      CHECK(count==1 && match);
    }
  } else if(name=="flags") {
    for(int i=0;i<5;++i) {
      auto f=sample(81+i,10010+i);
      if(i==0) f.speed=0;
      if(i==1) f.speed=-1;
      if(i==2) f.status=0;
      if(i==3) f.status=8;
      if(i==4) f.fault=1;
      CHECK(!f.usable());
      CHECK(s.receive(f,110+i));
      s.finish(s.begin(110+i,110+i),1,2,true,false);
      CHECK(blocked(s,110+i));
    }
  } else if(name=="nonfinite") {
    Parser parser;
    uint16_t seq=81;
    for(float v:{NAN,INFINITY,-INFINITY}) for(int offset:{12,16,20,24}) {
      std::array<Byte,34> p{0xa5,0x5a,1,1,0,0,24,0};
      put16(&p[4],seq); put32(&p[8],10000+seq);
      p[28]=1; p[29]=1; p[30]=1;
      putFloat(&p[24],15); putFloat(&p[offset],v);
      put16(&p[32],crc(p.data(),32));
      bool rejected=false;
      parser.feed(p.data(),p.size(),[&](Feedback f){
        rejected=!f.usable() && s.receive(f,seq+30);
      });
      CHECK(rejected && blocked(s,seq+30));
      ++seq;
    }
    CHECK(parser.malformed==12 && parser.bad_crc==0);
  } else if(name=="duplicate") {
    CHECK(!s.receive(first,145));
    CHECK(s.snapshot(150).valid && blocked(s,151));
  } else if(name=="frozen") {
    for(int i=1;i<=6;++i) CHECK(s.receive(sample(80+i,10000),100+10*i));
    CHECK(blocked(s,160) && !s.begin(160,160).pose.pose_ok());
  } else if(name=="disconnect") {
    s.disconnect();
    s.finish(frame,1,2,true,false);
    CHECK(blocked(s,101));
    CHECK(s.receive(sample(81,10000),105) && blocked(s,105));
    CHECK(s.receive(sample(82,10010),110));
    CHECK(s.begin(110,110).pose.pose_ok() && blocked(s,110));
  } else if(name=="reboot") {
    CHECK(!s.receive(sample(0,0),105));
    CHECK(blocked(s,151));
    CHECK(s.receive(sample(1,10),160) && blocked(s,160));
    CHECK(s.receive(sample(2,20),170));
    CHECK(s.begin(170,170).pose.pose_ok() && blocked(s,170));
  } else if(name=="rollover") {
    State wrap(settings);
    CHECK(wrap.receive(sample(65535,0xfffffffau),100));
    CHECK(wrap.receive(sample(0,4),110));
    CHECK(wrap.begin(110,110).pose.stamp==4);
  } else return 2;
}
