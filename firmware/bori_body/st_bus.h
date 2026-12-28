#pragma once
#include <stdint.h>
#include <math.h>

namespace st {
constexpr unsigned count=12;
constexpr uint8_t broadcast=254;
struct Calibration {
  float lo=0,hi=0;
  int first=0,last=0;
  bool valid() const {return hi>lo;}
  bool set(float l,float h,float a,float b) {
    if (!(l>=-3.141593f && l<h && h<=3.141593f && h-l<=3.141593f &&
          a>=0 && a<=4095 && b>=0 && b<=4095 && a!=b &&
          a==floorf(a) && b==floorf(b) && fabsf(a-b)<=2048)) return false;
    lo=l; hi=h; first=int(a); last=int(b); return true;
  }
  bool accepts(float a) const {return valid() && a>=lo && a<=hi;}
  int ticks(float a) const {return lroundf(first+(a-lo)*(last-first)/(hi-lo));}
};
struct Frame {
  uint8_t b[128];
  unsigned n;
  Frame(uint8_t id,uint8_t op): b{255,255,id,0,op},n(5) {}
  void add(uint8_t a){b[n++]=a;}
  void word(uint16_t a){add(a);add(a>>8);}
  void finish(){
    b[3]=n-3;
    uint8_t sum=0;
    for(unsigned i=2;i<n;i++) sum+=b[i];
    add(~sum);
  }
};
inline bool valid(const uint8_t* b,unsigned n,uint8_t id) {
  if(n<6 || b[0]!=255 || b[1]!=255 || b[2]!=id || b[3]!=n-4 || b[4]) return false;
  uint8_t sum=0;
  for(unsigned i=2;i<n;i++) sum+=b[i];
  return sum==255;
}
inline Frame goals(const uint16_t* pos) {
  Frame f(broadcast,0x83);
  f.add(41); f.add(7);
  for(unsigned i=0;i<count;i++){
    f.add(i+1); f.add(40); f.word(pos[i]); f.word(0); f.word(1000);
  }
  f.finish(); return f;
}
inline Frame torque(bool on) {
  Frame f(broadcast,0x83);
  f.add(40); f.add(1);
  for(unsigned i=1;i<=count;i++){f.add(i);f.add(on);}
  f.finish(); return f;
}
}
