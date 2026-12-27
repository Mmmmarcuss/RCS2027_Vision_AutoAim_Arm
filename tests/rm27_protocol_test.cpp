#include "io/rm27/state.hpp"
#include <iostream>
using namespace rm27;
#define CHECK(x) do { if (!(x)) { std::cerr<<"failed line "<<__LINE__<<": "<<#x<<"\n"; return 1; } } while(false)
int main() {
  CHECK(crc(reinterpret_cast<const Byte*>("123456789"),9)==0x4b37);
  // Fixed peer vectors from docs. Do not generate their CRC with the code under test.
  const std::array<Byte,34> sample{
    0xa5,0x5a,1,1,42,0,24,0,0xe8,3,0,0,0,0,0x48,0x41,0,0,0x40,0x40,
    0,0,0x80,0xbf,0,0,0x70,0x41,1,2,3,0,0xf9,0x72};
  const Packet reply{
    0xa5,0x5a,1,2,8,0,15,0,0xce,9,0,0,0,0,0x48,0x41,0,0,0x40,0x40,1,0,0,0x17,0x61};
  Feedback peer;
  Parser parser;
  parser.feed(sample.data(),sample.size(),[&](Feedback x){peer=x;});
  CHECK(peer.seq==42 && peer.stamp==1000 && peer.yaw==12.5f && peer.pitch==-3 && peer.roll==-1);
  CHECK(peer.speed==15 && peer.mode==1 && peer.color==2 && peer.usable());
  CHECK(encode(8,{2510,peer.yaw,peer.pitch,true,false,0})==reply);
  for(Byte v : {Byte{0},Byte{2}}) {
    auto unsupported=sample;
    unsupported[2]=v;
    put16(&unsupported[32],crc(unsupported.data(),32));
    parser.feed(unsupported.data(),unsupported.size(),[&](Feedback){peer={};});
  }
  CHECK(parser.malformed==2 && peer.seq==42);
  std::array<Byte,34> data{0xa5,0x5a,1,1,0xff,0xff,24,0};
  put32(&data[8],0xfffffffcu);
  putFloat(&data[12],-12.5f); putFloat(&data[16],3.25f);
  putFloat(&data[20],1.0f); putFloat(&data[24],15.0f);
  data[28]=2; data[29]=1; data[30]=0xff; data[31]=0xf0;
  put16(&data[32],crc(data.data(),32));
  Parser p;
  Feedback f;
  int got=0;
  auto cb=[&](Feedback x){ ++got; f=x; };
  Byte noise[]{0,0xa5,0x5a,2,1,1,1,24,0,0xa5};
  p.feed(noise,sizeof(noise),cb);
  auto bad=data; bad[12]^=1;
  p.feed(bad.data(),bad.size(),cb);
  CHECK(!got && p.bad_crc==1 && p.malformed==1);
  for(auto b:data) p.feed(&b,1,cb);
  CHECK(got==1 && f.seq==65535 && f.yaw==-12.5 && f.pitch==-3.25 && f.status==11 && !f.fault);
  std::vector<Byte> pair(data.begin(),data.end());
  pair.insert(pair.end(),data.begin(),data.end());
  p.feed(pair.data(),pair.size(),cb); CHECK(got==3);
  Settings cfg; cfg.commissioned=true; cfg.allow_advice=true;
  // A newer, CRC-correct invalid payload must revoke even an in-flight result.
  for (int offset : {12,16,20,24,28,29,30,31}) {
    State test(cfg);
    CHECK(test.receive(peer,100));
    test.capture(100);
    auto previous=test.begin(100,100);
    test.finish(previous,2,3,true,true);
    CHECK(test.snapshot(100).valid);
    auto next=sample;
    put16(&next[4],43); put32(&next[8],1005);
    if(offset<28) putFloat(&next[offset],std::numeric_limits<float>::infinity());
    else next[offset]=offset==30 ? 1 : offset==31 ? 2 : 3;
    put16(&next[32],crc(next.data(),32));
    parser.feed(next.data(),next.size(),[&](Feedback x){test.receive(x,105);});
    CHECK(!test.snapshot(105).valid && !(test.snapshot(105).fault&Timeout));
    test.finish(previous,2,3,true,true);
    CHECK(!test.snapshot(106).valid && !test.receive(peer,106));
    test.finish(test.begin(105,106),2,3,true,true);
    auto blocked=test.snapshot(106);
    CHECK(!blocked.valid && !blocked.advice && !blocked.yaw && !blocked.pitch);
    CHECK(blocked.fault==(offset<24 ? Pose : 0));
    auto restored=peer;
    restored.seq=44; restored.stamp=1010;
    CHECK(test.receive(restored,110));
    test.finish(previous,2,3,true,true);
    CHECK(!test.snapshot(110).valid);
    test.finish(test.begin(110,111),2,3,true,true);
    CHECK(test.snapshot(111).valid);
  }
  {
    State frozen(cfg);
    CHECK(frozen.receive(peer,100));
    frozen.capture(100);
    auto before=frozen.begin(100,100);
    frozen.finish(before,2,3,true,false);
    CHECK(frozen.snapshot(100).valid);
    auto stale=peer;
    ++stale.seq;
    CHECK(!frozen.receive(stale,105));
    frozen.finish(before,2,3,true,false);
    CHECK(!frozen.snapshot(105).valid && (frozen.snapshot(105).fault&Pose));
    ++stale.seq;
    stale.stamp+=10;
    CHECK(frozen.receive(stale,110));
    CHECK(!frozen.snapshot(110).valid && !frozen.begin(100,110).pose.usable());
  }
  State s(cfg);
  CHECK(s.snapshot(10).fault==(Camera|Pose|Timeout));
  CHECK(s.receive(f,0xfffffffcu));
  CHECK(!s.receive(f,0xfffffffeu));
  auto prev=f;
  f.seq=0; f.stamp=1;
  CHECK(s.receive(f,1) && !s.receive(prev,2));
  s.capture(0xfffffffdu);
  auto frame=s.begin(0xfffffffdu,3);
  CHECK(frame.pose.usable() && frame.pose.seq==65535);
  s.finish(frame,2.5f,-1.0f,true,true);
  auto out=encode(0x1234,s.snapshot(3));
  CHECK(out[4]==0x34 && out[5]==0x12 && out[6]==15 && out[20] && out[21]);
  CHECK(f32(&out[12])==2.5f && f32(&out[16])==1 && crc(out.data(),23)==u16(&out[23]));
  CHECK(f32(&encode(2,{0,0,4,true,false,0})[16])==-4);
  CHECK(!s.snapshot(52).valid && (s.snapshot(52).fault&Pose));
  CHECK(s.snapshot(160).fault&Camera);
  f.mode=1; f.seq++; f.stamp+=5;
  s.receive(f,170); s.capture(170);
  s.finish(frame,1,1,true,true);
  CHECK(!s.begin(169,171).pose.usable());
  CHECK(!s.snapshot(171).valid);
  frame=s.begin(170,171);
  s.finish(frame,1,1,true,true);
  CHECK(s.snapshot(171).valid && !s.snapshot(171).advice);
  f.seq++; f.stamp+=5; f.mode=0; s.receive(f,175);
  s.finish(s.begin(175,176),1,1,true,true);
  CHECK(!s.snapshot(176).valid);
  s.fault(Inference,true);
  CHECK(s.snapshot(176).fault&Inference);
  s.disconnect();
  CHECK(!s.snapshot(176).valid);
  f.seq=4; f.stamp=215; f.speed=0; f.status=1;
  s.receive(f,215);
  auto calibration=s.begin(215,216).pose;
  CHECK(calibration.pose_ok() && !calibration.usable());
  f.seq=5; f.stamp=220; f.mode=2; f.speed=15; f.status=3;
  s.fault(Inference,false);
  s.receive(f,220);
  s.capture(220);
  s.finish(s.begin(220,221),2,3,true,true);
  CHECK(s.snapshot(221).valid);
  f.seq++; f.stamp+=45; s.receive(f,265);
  f.seq++; f.stamp+=45; s.receive(f,310);
  s.capture(310);
  CHECK(s.snapshot(310).fault==Timeout);
  f.seq++; f.stamp+=5; f.color=0; s.receive(f,315);
  s.finish(s.begin(315,315),2,3,true,true);
  CHECK(!s.snapshot(315).valid);
  f.seq++; f.stamp+=5; f.fault=1; s.receive(f,320);
  CHECK(s.snapshot(320).fault&Pose);
  f.seq++; f.stamp+=5; f.fault=8; s.receive(f,325);
  CHECK(s.snapshot(325).fault&Pose);
  State safe(Settings{});
  f.fault=0; f.color=1;
  CHECK(safe.receive(f,0));
  safe.capture(0);
  safe.finish(safe.begin(0,0),1,2,true,true);
  const auto inhibited=encode(0,safe.snapshot(0));
  CHECK(inhibited[22]==Config && !inhibited[20] && !inhibited[21]);
  CHECK(!u32(&inhibited[12]) && !u32(&inhibited[16]));
  const auto repeated=encode(1,safe.snapshot(10));
  CHECK(u32(&repeated[8])==u32(&inhibited[8]) && u16(&repeated[4])==1);
  bad=sample;
  bad[12]^=1;
  parser.feed(bad.data(),bad.size(),[&](Feedback x){safe.receive(x,40);});
  CHECK(parser.bad_crc==1 && (safe.snapshot(51).fault&Pose));
  CHECK(encode(1,{0,0,0,false,true,0})[21]==0);
  std::cout<<"RM27 protocol, parser, rollover, timeout and interlock checks passed\n";
}
