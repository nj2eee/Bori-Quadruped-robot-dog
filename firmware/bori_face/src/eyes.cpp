// SSD1306 vertical page layout. Also built as the ROS preview library.
#include <stdint.h>
#include <math.h>
#include <string.h>

static bool star(int x, int y) {
    static const int vx[] = {0,8,29,13,18,0,-18,-13,-29,-8};
    static const int vy[] = {-30,-10,-9,5,26,15,26,5,-9,-10};
    bool inside = false;
    for (int i=0,j=9; i<10; j=i++) {
        if ((vy[i]>y)!=(vy[j]>y) &&
            x < vx[i]+(vx[j]-vx[i])*(y-vy[i])/(vy[j]-vy[i]))
            inside = !inside;
    }
    return inside;
}

extern "C" void draw_eye(uint8_t *out, const char *name, int right, uint32_t ms) {
    memset(out,0,1024);
    const float phase = ms * .0062831853f;
    const int beat = int(3*sinf(phase*2));
    const int gaze = (!strcmp(name,"left") || !strcmp(name,"look_left")) ? -23 : (!strcmp(name,"right") || !strcmp(name,"look_right")) ? 23 :
                     int(5*sinf(phase*.28f));
    const bool blink = (ms%4230 > 4060 || ms%7310 > 7170);
    const int side = right ? -1 : 1;
    const char mode = name[0]; // distinct first letters except run/rest and sleep/shake
    const bool hearts = !strcmp(name,"rest"), shake = !strcmp(name,"shake");
    const bool run = !strcmp(name,"run"), sleep = !strcmp(name,"sleep");
    const bool worried = !strcmp(name,"worried");
    const bool happy = !strcmp(name,"walk");
    const int radius = 22 + beat;
    const int tilt = int(5*sinf(phase*2));
    for (int py=0; py<64; ++py) for (int px=0; px<128; ++px) {
        int x=px-64, y=py-32;
        // Mirror the entire running eye, including its highlight and blink.
        if (run && right) x = 63-px;
        bool lit=false;
        if (hearts) {
            int a=abs(x)-radius/2, b=y+radius/3;
            lit = a*a+b*b <= radius*radius/2 ||
                  (y>=-radius/3 && abs(x)+y<=radius && abs(x)<=radius+radius/5);
        } else if (worried) {
            // Raised inner brow, trembling pupil and a small glint.
            int u=right ? 63-px : x;
            int v=y-7, d=u-3-beat/2;
            bool brow = abs(u)<28 && abs(y+20+u/3)<=2;
            bool oval = u*u*4+v*v*3<1450;
            bool pupil = d*d+(v-3)*(v-3)<94;
            bool glint = (d+3)*(d+3)+v*v<9;
            lit = brow || (oval && (!pupil || glint));
        } else if (mode=='x') {
            lit = abs(abs(x)-abs(y))<=6 && abs(x)<=24 && abs(y)<=24;
        } else if (mode=='d') {
            lit = star(x+side*y*tilt/20,y-beat/2);
        } else if (mode=='f') {
            lit = (abs(x)<=5 && y>=-25 && y<10) || x*x+(y-21)*(y-21)<36;
        } else if (mode=='j') {
            lit = px>=32 && px<96 && py>=28 && py<36;
        } else if (shake) {
            // Hold a matching caret on each OLED throughout the handshake.
            lit = abs(x)<=32 && abs(y+16-abs(x))<=6;
        } else if (sleep || blink) {
            lit = abs(x)<31 && abs(y-9+x*x/94)<=3;
        } else if (happy) {
            lit = abs(x)<30 && abs(y+9-x*x/48-beat)<=5;
        } else {
            if (!run) x-=gaze;
            int r=x*x+y*y;
            if (mode=='b') {
                lit = r<830 && (r>600 || (x+8)*(x+8)+(y+9)*(y+9)<75 ||
                      (x-8)*(x-8)+(y-6)*(y-6)<24);
            } else {
                lit = r<680 && (x+8)*(x+8)+(y+10)*(y+10)>43;
                if (run) lit &= y>x/2-9;
            }
        }
        if (lit) out[(py/8)*128+px] |= uint8_t(1u<<(py%8));
    }
}
