#pragma once
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <vector>

namespace rm27 {
using Byte = uint8_t;
using Packet = std::array<Byte, 25>;
inline constexpr Byte version = 1;  // 0 is invalid. Only V1 is supported.
inline constexpr Byte status_mask = 0x09;  // bit0 IMU valid, bit3 control active
static_assert(sizeof(float)==4 && std::numeric_limits<float>::is_iec559);

// Both structs use vision coordinates in degrees. Wire Pitch is positive up,
// opposite to the internal rotation about +Y. Convert once at each UART boundary.
struct Feedback {
  uint16_t seq{};
  uint32_t stamp{};
  float yaw{}, pitch{}, roll{}, speed{};
  Byte mode{}, color{}, status{}, fault{};

  bool finite_angles() const {
    return std::isfinite(yaw) && std::isfinite(pitch) && std::isfinite(roll);
  }
  bool pose_ok() const {
    return (status & 1) && !(fault & 0x09) && finite_angles();
  }
  bool usable() const {
    return pose_ok() && !fault && std::isfinite(speed) && speed>=14.0f &&
           (mode==1 || mode==2) && (color==1 || color==2);
  }
};
struct Output {
  uint32_t stamp{};
  float yaw{}, pitch{};
  bool valid{}, advice{};
  Byte fault{};
};
enum Fault : Byte { Camera=1, Inference=2, Pose=4, Timeout=8, Config=16 };

// CRC-16/MODBUS, low byte first. Exclude the two CRC bytes.
inline uint16_t crc(const Byte* p, size_t n) {
  uint16_t v=0xffff;
  while(n--) {
    v ^= *p++;
    for(int k=0;k<8;k++) v=(v>>1)^((v&1)?0xa001:0);
  }
  return v;
}
inline uint16_t u16(const Byte* p) { return p[0] | (p[1]<<8); }
inline uint32_t u32(const Byte* p) { return u16(p) | (uint32_t(u16(p+2))<<16); }
inline float f32(const Byte* p) {
  uint32_t bits=u32(p);
  float f; std::memcpy(&f,&bits,4); return f;
}
inline void put16(Byte* p,uint16_t n) { p[0]=Byte(n); p[1]=Byte(n>>8); }
inline void put32(Byte* p,uint32_t n) { put16(p,uint16_t(n)); put16(p+2,uint16_t(n>>16)); }
inline void putFloat(Byte* p,float f) {
  uint32_t n; std::memcpy(&n,&f,4); put32(p,n);
}
inline Packet encode(uint16_t seq, const Output& o) {
  Packet p{0xa5,0x5a,version,2,0,0,15,0};
  put16(&p[4],seq);
  put32(&p[8],o.stamp);
  p[22]=o.fault & 31;
  if (!std::isfinite(o.yaw) || !std::isfinite(o.pitch)) p[22]|=Inference;
  if(o.valid && !p[22]) {
    putFloat(&p[12],o.yaw); putFloat(&p[16],-o.pitch);
    p[20]=1; p[21]=o.advice;
  }
  put16(&p[23],crc(p.data(),23));
  return p;
}

// Byte-wise resync preserves an SOF nested inside a damaged frame.
class Parser {
  std::vector<Byte> buf;
 public:
  uint64_t bad_crc=0, malformed=0;
  template<class F> void feed(const Byte* bytes,size_t n,F accept) {
    feed_raw(bytes,n,[&](const Feedback& f,const Byte*,size_t){ accept(f); });
  }
  // Raw bytes are valid only during the synchronous callback.
  template<class F> void feed_raw(const Byte* bytes,size_t n,F accept) {
    for(size_t i=0;i<n;i++) {
      buf.push_back(bytes[i]);
      while(!buf.empty()) {
        const auto p=buf.data();
        if(p[0]!=0xa5 || (buf.size()>1 && p[1]!=0x5a)) {
          buf.erase(buf.begin()); continue;
        }
        if(buf.size()<8) break;
        if(p[2]!=version || p[3]!=1 || u16(p+6)!=24) {
          ++malformed; buf.erase(buf.begin()); continue;
        }
        if(buf.size()<34) break;
        if(crc(p,32)!=u16(p+32)) {
          ++bad_crc; buf.erase(buf.begin()); continue;
        }
        Feedback f{u16(p+4),u32(p+8),f32(p+12),-f32(p+16),f32(p+20),f32(p+24),
                   p[28],p[29],Byte(p[30]&status_mask),Byte(p[31]&0x0f)};
        // Keep the sequence barrier even for a bad payload. State revokes the old result.
        if(f.mode>2 || f.color>2 || !f.finite_angles() || !std::isfinite(f.speed)) ++malformed;
        accept(f,p,buf.size());
        buf.clear();
      }
    }
  }
};
} // namespace rm27
