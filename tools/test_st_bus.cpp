// Offline byte-level tests. No USB or physical servos.
#include "../firmware/bori_body/st_bus.h"
#include <cassert>
#include <cstdio>
#include <cstring>

int main(){
  st::Calibration c;
  assert(!c.valid() && !c.set(-1,1,-1,2000) && !c.set(-1,1,0,3000));
  assert(!c.set(-1,1,2000,2000) && !c.set(-1,1,1.5,1000));
  assert(c.set(-1,1,3000,1000) && c.ticks(-1)==3000 && c.ticks(0)==2000);
  assert(!c.accepts(NAN) && !c.accepts(1.01));
  uint16_t pos[12];
  for(int i=0;i<12;i++)pos[i]=2048+i;
  auto g=st::goals(pos);
  uint8_t prefix[]={255,255,254,100,131,41,7,1,40,0,8,0,0,232,3};
  assert(g.n==104 && !memcmp(prefix,g.b,sizeof prefix));
  unsigned sum=0;
  for(unsigned i=2;i<g.n;i++)sum+=g.b[i];
  assert(sum%256==255);
  for(int i=0;i<12;i++)assert(g.b[7+8*i]==i+1 && g.b[9+8*i]==i);
  auto t=st::torque(true);
  assert(t.n==32 && t.b[5]==40 && t.b[29]==12 && t.b[30]==1);
  st::Frame req(1,2);req.add(56);req.add(2);req.finish();
  uint8_t expected[]={255,255,1,4,2,56,2,190};
  assert(!memcmp(req.b,expected,sizeof expected));
  uint8_t resp[]={255,255,1,4,0,0,8,242};
  assert(st::valid(resp,8,1) && !st::valid(resp,7,1) && !st::valid(resp,8,2));
  resp[5]=1; assert(!st::valid(resp,8,1));
  resp[5]=0;resp[4]=1;resp[7]--;assert(!st::valid(resp,8,1));
  puts("PASS encoder calibration, sync frames, ID, status, length and checksum");
}
