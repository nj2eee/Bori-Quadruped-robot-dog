#include <Arduino.h>
#include <Wire.h>

extern "C" void draw_eye(uint8_t*, const char*, int, uint32_t);
TwoWire leftBus(PB7, PB6), rightBus(PB3, PB10); // SDA, SCL
static uint8_t pixels[1024];

struct Screen {
    TwoWire &bus;
    uint8_t address;
    bool packet(uint8_t control, const uint8_t *data, size_t size) {
        bus.beginTransmission(address);
        bus.write(control);
        bus.write(data, size);
        return bus.endTransmission()==0;
    }
    void probe() {
        static const uint8_t init[] = {0xae,0xd5,0x80,0xa8,63,0xd3,0,0x40,0x8d,0x14,
            0x20,0,0xa1,0xc8,0xda,0x12,0x81,0x7f,0xd9,0xf1,0xdb,0x40,0xa4,0xa6,0xaf};
        for (address=0x3c; address<=0x3d; ++address)
            if (packet(0,init,sizeof init)) return;
        address=0;
    }
    void show() {
        static const uint8_t range[]={0x21,0,127,0x22,0,7};
        if (!address) return;
        bool ok=packet(0,range,sizeof range);
        for (size_t i=0; ok && i<sizeof pixels; i+=16)
            ok=packet(0x40,pixels+i,16);
        if (!ok) address=0;
    }
};
Screen eyes[]={{leftBus,0},{rightBus,0}};
const char *states[]={"idle","left","right","walk","run","sleep","rest","shake",
                      "beg","jump","dance","x","fault","worried","look_left","look_right"};
const char *state="fault";
uint32_t lastRx, lastFrame, lastProbe;
void setup() {
    Serial.begin(115200);
    for (auto &eye:eyes) {
        eye.bus.begin();
        eye.bus.setClock(400000);
        eye.probe();
    }
}
void loop() {
    static char line[24];
    static unsigned used=0;
    uint32_t now=millis();
    while (Serial.available()) {
        char c=Serial.read();
        if (c!='\n') {
            if (used<sizeof line-1) line[used++]=c;
            continue;
        }
        line[used]=0;
        if (!strcmp(line,"FACE?")) {
            Serial.print("BORI_FACE,1,");
            Serial.print(eyes[0].address,HEX);
            Serial.print(",");
            Serial.println(eyes[1].address,HEX);
        } else if (!strncmp(line,"FACE,",5)) {
            for (auto s:states) if (!strcmp(line+5,s)) {
                state=s;
                lastRx=now;
            }
        }
        used=0;
    }
    if (now-lastRx>1000) state="fault";
    if (now-lastProbe>=2000) {
        lastProbe=now;
        for (auto &eye:eyes) if (!eye.address) eye.probe();
    }
    if (now-lastFrame<70) return;
    lastFrame=now;
    for (int i=0;i<2;++i) {
        draw_eye(pixels,state,i,now);
        eyes[i].show();
    }
}
