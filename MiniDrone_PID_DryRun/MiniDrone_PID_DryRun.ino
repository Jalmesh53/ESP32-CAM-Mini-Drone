/*
  Mini Drone - PID and motor mixer DRY RUN (no PWM output)
  AI Thinker ESP32-CAM, Arduino ESP32 core 2.0.17
  MPU6500/MPU6050, SDA13 SCL14, AD0=GND.
  DRV8833 inputs are held LOW; no flight or camera control.
  Remove propellers and isolate motor power before testing.
  GPIO3 is UART RX; do not use Serial while assembled.
  Existing saved axis calibration is preserved.
  All PID gains below are simulation-only examples, not flight tuning.
*/
#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <math.h>
#include <string.h>

static constexpr int SDA_PIN=13, SCL_PIN=14, WHITE_LED=4, RED_LED=33;
static constexpr int MOTOR_PINS[]={12,15,2,3}; // M1 FL, M2 FR, M3 RL, M4 RR
static constexpr char SSID[]="MiniDrone-IMU", PASSWORD[]="drone1234";
static constexpr float RAD=0.0174532925199433f, DEG=57.2957795130823f;
static constexpr uint32_t MAP_MAGIC=0x4D445631;
static constexpr int CAPTURE_N=200; // approximately 1 second at 200 Hz

struct V {
  float x,y,z;
  V operator+(V b) const {return {x+b.x,y+b.y,z+b.z};}
  V operator-(V b) const {return {x-b.x,y-b.y,z-b.z};}
  V operator*(float s) const {return {x*s,y*s,z*s};}
  V operator/(float s) const {return (*this)*(1.0f/s);}
};
struct Q { float w,x,y,z; };
struct Mapping { uint32_t magic; V x,y,z; };
enum Phase : uint8_t { WAIT_LEVEL, CAP_LEVEL, WAIT_FRONT, CAP_FRONT,
  WAIT_LEFT, CAP_LEFT, WAIT_FINAL, CAP_FINAL, READY, ERROR_SENSOR };
enum Cmd : uint8_t { LEVEL, FRONT, LEFT, FINISH, REMAP, SCAN };
struct Snapshot {
  bool connected, mapped;
  uint8_t addr, who, phase, progress;
  V rawA, rawG, bodyA, bodyG;
  Q q;
  float roll,pitch,yaw,hz;
  uint32_t sampleMs, errors;
  char status[112], scan[192];
  bool simReady;
  float virtualMotor[4];
  float correction[3];
  float rateTarget[3];
};
struct Stats {
  int n;
  V ma,mg,sa,sg;
  void clear(){n=0; ma=mg=sa=sg={0,0,0};}
  void push(V a,V g){
    ++n;
    V da=a-ma, dg=g-mg;
    ma=ma+da/float(n); mg=mg+dg/float(n);
    V ea=a-ma, eg=g-mg;
    sa=sa+V{da.x*ea.x,da.y*ea.y,da.z*ea.z};
    sg=sg+V{dg.x*eg.x,dg.y*eg.y,dg.z*eg.z};
  }
  bool still() const {
    if(n<CAPTURE_N) return false;
    float av=(sa.x+sa.y+sa.z)/(n-1);
    float gv=(sg.x+sg.y+sg.z)/(n-1);
    float am=sqrtf(ma.x*ma.x+ma.y*ma.y+ma.z*ma.z);
    float gm=sqrtf(mg.x*mg.x+mg.y*mg.y+mg.z*mg.z);
    // Allow the observed stationary gyro offset; reject changing motion.
    return am>0.80f && am<1.20f && gm<50.0f &&
           av<0.001225f && gv<1.44f;
  }
};

// Explicit declarations prevent Arduino's sketch preprocessor from
// generating prototypes before the custom vector/phase types.
static float dot(V a,V b);
static V cross(V a,V b);
static float norm(V a);
static V unit(V a);
static V body(V a,const Mapping &m);
static bool validMap(const Mapping &m);
static bool readIMU(V &a,V &g);
static void waiting(Phase p,const char *msg);
static void startCapture(Phase p,const char *msg);
static void estimate(V a,V g,float dt);
static void command(Cmd c);
static void sendCommand(Cmd c);

static float dot(V a,V b){return a.x*b.x+a.y*b.y+a.z*b.z;}
static V cross(V a,V b){return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};}
static float norm(V a){return sqrtf(dot(a,a));}
static V unit(V a){float n=norm(a);return n>1e-6f?a/n:V{0,0,0};}
static float clip(float f,float lo,float hi){return f<lo?lo:f>hi?hi:f;}
static V body(V a,const Mapping &m){return {dot(m.x,a),dot(m.y,a),dot(m.z,a)};}
static bool validMap(const Mapping &m){
  return m.magic==MAP_MAGIC && fabsf(norm(m.x)-1)<.02f &&
    fabsf(norm(m.y)-1)<.02f && fabsf(norm(m.z)-1)<.02f &&
    fabsf(dot(m.x,m.y))<.02f && fabsf(dot(m.x,m.z))<.02f &&
    fabsf(dot(m.y,m.z))<.02f && dot(cross(m.x,m.y),m.z)>.98f;
}

static QueueHandle_t snapshots,commands;
static WebServer server(80);
static Snapshot s={};
static Mapping imuAxisMap={};
static Stats stats;
static V levelZ={0,0,1},bias={0,0,0};
static bool reuseMap=false;
static Preferences prefs;
static bool prefsOK=false;
static uint32_t lastUs=0;
static int failures=0;
static uint8_t scanAddress=0,scanCount=0;
static char scanText[192]={};

static void setStatus(const char *msg){snprintf(s.status,sizeof s.status,"%s",msg);}
static bool writeReg(uint8_t a,uint8_t r,uint8_t v){
  Wire.beginTransmission(a); Wire.write(r); Wire.write(v); return Wire.endTransmission()==0;
}
static bool readRegs(uint8_t a,uint8_t r,uint8_t *out,uint8_t n){
  Wire.beginTransmission(a); Wire.write(r);
  if(Wire.endTransmission(false)!=0) return false;
  if(Wire.requestFrom(a,n)!=n){while(Wire.available())Wire.read();return false;}
  for(uint8_t i=0;i<n;i++)out[i]=Wire.read();
  return true;
}
static int16_t wordAt(const uint8_t *p){return int16_t((uint16_t(p[0])<<8)|p[1]);}
static bool readIMU(V &a,V &g){
  uint8_t b[14];
  if(!readRegs(s.addr,0x3B,b,14))return false;
  a={wordAt(b)/8192.0f,wordAt(b+2)/8192.0f,wordAt(b+4)/8192.0f};
  g={wordAt(b+8)/65.5f,wordAt(b+10)/65.5f,wordAt(b+12)/65.5f};
  return true;
}
static bool initIMU(){
  for(uint8_t addr=0x68;addr<=0x69;++addr){
    uint8_t id=0;
    if(!readRegs(addr,0x75,&id,1))continue;
    s.addr=addr;s.who=id;
    if(id!=0x68 && id!=0x70)continue;
    if(!writeReg(addr,0x6B,0x80))continue;
    vTaskDelay(pdMS_TO_TICKS(100));
    if(!writeReg(addr,0x6B,0x01)||!writeReg(addr,0x6C,0x00))continue;
    vTaskDelay(pdMS_TO_TICKS(30));
    // DLPF ~41-44 Hz, 200 Hz output, +/-500 dps, +/-4g.
    if(!writeReg(addr,0x1A,3)||!writeReg(addr,0x19,4)||
       !writeReg(addr,0x1B,8)||!writeReg(addr,0x1C,8))continue;
    if(id==0x70&&!writeReg(addr,0x1D,3))continue;
    return true;
  }
  return false;
}
// Cascaded angle-to-rate controller. These gains are ONLY diagnostic.
// Units: angle in deg, rate in deg/s, controller output normalized.
struct DemoPID {
  float i, prev, derivative;
  bool initialized;
  void reset(){i=prev=derivative=0;initialized=false;}
  float step(float target,float measured,float dt,bool yaw){
    const float kp=yaw?.0020f:.0030f;
    const float ki=yaw?0.0f:.0004f;
    const float kd=yaw?0.0f:.00012f;
    const float limit=yaw?.10f:.15f;
    float error=target-measured;
    if(!initialized){prev=measured;initialized=true;}
    float rawD=(measured-prev)/dt;
    derivative += (rawD-derivative)*dt/(.035f+dt);
    prev=measured;
    // Leak stored correction in this non-actuating bench simulation.
    float trial=clip(i*(1.0f-dt*.5f)+ki*error*dt,-.04f,.04f);
    float sum=kp*error+trial-kd*derivative;
    if((sum>limit && error>0)||(sum< -limit && error<0)){
      trial=i*(1.0f-dt*.5f);
    }
    i=trial;
    return clip(kp*error+i-kd*derivative,-limit,limit);
  }
};
static DemoPID demoPID[3]={};
static void resetDemo(){
  s.simReady=false;
  for(int k=0;k<4;k++)s.virtualMotor[k]=0;
  for(int k=0;k<3;k++){
    demoPID[k].reset();
    s.correction[k]=0;s.rateTarget[k]=0;
  }
}
// Virtual thrust fractions only, never converted to PWM.
static void mixDemo(float r,float p,float y,float *m){
  constexpr float base=.50f;
  // +roll = left up, +pitch = front up, +yaw = nose left.
  // Yaw assumes M1/M4 CW and M2/M3 CCW when seen from above.
  m[0]=clip(base+r+p+y,0,1); // M1 front left
  m[1]=clip(base-r+p-y,0,1); // M2 front right
  m[2]=clip(base+r-p-y,0,1); // M3 rear left
  m[3]=clip(base-r-p+y,0,1); // M4 rear right
}
static void runDemo(float dt){
  if(!s.connected||!s.mapped||s.phase!=READY||
     !isfinite(dt)||dt<=0||dt>.050f||
     !isfinite(s.roll)||!isfinite(s.pitch)||
     fabsf(s.roll)>50||fabsf(s.pitch)>50){
    resetDemo();return;
  }
  // Outer P loop targets level. Inner PID loop targets body rates.
  s.rateTarget[0]=clip(-3.0f*s.roll,-120,120);
  s.rateTarget[1]=clip(-3.0f*s.pitch,-120,120);
  s.rateTarget[2]=0; // Yaw rate damping; no absolute heading reference.
  s.correction[0]=demoPID[0].step(s.rateTarget[0],s.bodyG.x,dt,false);
  s.correction[1]=demoPID[1].step(s.rateTarget[1],-s.bodyG.y,dt,false);
  s.correction[2]=demoPID[2].step(0,s.bodyG.z,dt,true);
  mixDemo(s.correction[0],s.correction[1],s.correction[2],s.virtualMotor);
  s.simReady=true;
}
static void resetAttitude(){resetDemo();s.q={1,0,0,0};s.roll=s.pitch=s.yaw=0;lastUs=0;}
static void waiting(Phase p,const char *msg){s.phase=p;s.progress=0;stats.clear();setStatus(msg);}
static void startCapture(Phase p,const char *msg){waiting(p,msg);}
static void saveMap(){
  if(prefsOK && prefs.putBytes("axes",&imuAxisMap,sizeof imuAxisMap)==sizeof imuAxisMap)
    setStatus("Ready - axis mapping saved. Relative yaw may drift.");
  else setStatus("Ready - axes valid for this session; save unavailable.");
}
static void completeCapture(){
  Phase p=Phase(s.phase);
  Phase retry=p==CAP_LEVEL?WAIT_LEVEL:p==CAP_FRONT?WAIT_FRONT:p==CAP_LEFT?WAIT_LEFT:WAIT_FINAL;
  if(!stats.still() || (p!=CAP_LEVEL && norm(stats.mg-bias)>3.0f)){
    waiting(retry,"Motion detected - hold still and retry.");return;
  }
  V up=unit(stats.ma);
  if(p==CAP_LEVEL){
    if(reuseMap && dot(up,imuAxisMap.z)<.985f){
      waiting(WAIT_LEVEL,"Not level relative to saved axes. Level drone or remap.");return;
    }
    levelZ=up;bias=stats.mg;
    if(reuseMap){
      resetAttitude();s.mapped=true;s.phase=READY;s.progress=100;
      setStatus("Ready - saved mapping loaded; gyro calibrated.");
    }else waiting(WAIT_FRONT,"Raise FRONT (M1 + M2) 25-45 degrees, hold, capture.");
    return;
  }
  if(p==CAP_FRONT || p==CAP_LEFT){
    float vertical=dot(up,levelZ);
    if(vertical>.94f || vertical<.50f){
      waiting(retry,"Tilt must be about 20-60 degrees. Hold and retry.");return;
    }
    V horizontal=unit(up-levelZ*vertical);
    if(p==CAP_FRONT){
      imuAxisMap={MAP_MAGIC,horizontal,unit(cross(levelZ,horizontal)),levelZ};
      // Re-orthogonalize to suppress numerical error.
      imuAxisMap.x=unit(cross(imuAxisMap.y,imuAxisMap.z));
      waiting(WAIT_LEFT,"Raise LEFT (M1 + M3) 25-45 degrees, hold, capture.");
    }else{
      if(dot(horizontal,imuAxisMap.y)<.90f || fabsf(dot(horizontal,imuAxisMap.x))>.40f){
        waiting(WAIT_LEFT,"Wrong side or diagonal tilt. Raise M1 + M3 only.");return;
      }
      waiting(WAIT_FINAL,"Place drone flat again, hold still, then finish.");
    }
    return;
  }
  if(p==CAP_FINAL){
    if(dot(up,levelZ)<.985f || !validMap(imuAxisMap)){
      waiting(WAIT_FINAL,"Return to the original level surface and retry.");return;
    }
    bias=stats.mg;
    resetAttitude();s.mapped=true;reuseMap=true;s.phase=READY;s.progress=100;
    saveMap();
  }
}
static void estimate(V a,V g,float dt){
  // q rotates body -> level/world. FLU body: +X front, +Y left, +Z up.
  Q q=s.q;
  V predictedUp={2*(q.x*q.z-q.w*q.y),2*(q.y*q.z+q.w*q.x),
                 1-2*(q.x*q.x+q.y*q.y)};
  float am=norm(a);
  V w=g*RAD;
  // Accelerometer feedback only while measured acceleration is near gravity.
  if(am>.85f && am<1.15f){
    V e=cross(a/am,predictedUp);
    w=w+e*2.0f;
  }
  float h=0.5f*dt;
  Q n={q.w-h*(q.x*w.x+q.y*w.y+q.z*w.z),
       q.x+h*(q.w*w.x+q.y*w.z-q.z*w.y),
       q.y+h*(q.w*w.y+q.z*w.x-q.x*w.z),
       q.z+h*(q.w*w.z+q.x*w.y-q.y*w.x)};
  float mag=sqrtf(n.w*n.w+n.x*n.x+n.y*n.y+n.z*n.z);
  if(!isfinite(mag)||mag<1e-6f){resetAttitude();return;}
  q=s.q={n.w/mag,n.x/mag,n.y/mag,n.z/mag};
  s.roll=atan2f(2*(q.w*q.x+q.y*q.z),1-2*(q.x*q.x+q.y*q.y))*DEG;
  // Standard FLU mathematical pitch is nose-down positive; display nose-UP positive.
  s.pitch=-asinf(clip(2*(q.w*q.y-q.z*q.x),-1,1))*DEG;
  s.yaw=atan2f(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))*DEG;
}
static void beginScan(){
  scanAddress=1;scanCount=0;
  snprintf(scanText,sizeof scanText,"SDA GPIO13 | SCL GPIO14 | 100 kHz\n");
  snprintf(s.scan,sizeof s.scan,"Scanning I2C bus..."); 
}
static void scanOne(){
  if(!scanAddress)return;
  Wire.beginTransmission(scanAddress);
  if(Wire.endTransmission()==0){
    ++scanCount;
    size_t len=strlen(scanText);
    if(len<sizeof(scanText)-26)
      snprintf(scanText+len,sizeof(scanText)-len,"Found 0x%02X\n",scanAddress);
  }
  if(++scanAddress>=127){
    scanAddress=0;
    size_t len=strlen(scanText);
    snprintf(scanText+len,sizeof(scanText)-len,"Total: %u | WHO_AM_I: 0x%02X",scanCount,s.who);
    snprintf(s.scan,sizeof s.scan,"%s",scanText);
  }
}
static void command(Cmd c){
  if(c==SCAN){beginScan();return;}
  if(!s.connected)return;
  switch(c){
    case REMAP:
      imuAxisMap={};reuseMap=false;s.mapped=false;
      if(prefsOK)prefs.remove("axes");
      resetAttitude();waiting(WAIT_LEVEL,"Place drone flat, then calibrate level.");break;
    case LEVEL:
      if(s.phase==WAIT_LEVEL || s.phase==READY || s.phase==CAP_LEVEL){
        s.mapped=false;resetAttitude();
        startCapture(CAP_LEVEL,"Capturing level and gyro bias. Do not move.");
      }break;
    case FRONT:
      if(s.phase==WAIT_FRONT)startCapture(CAP_FRONT,"Capturing front tilt. Hold still.");
      break;
    case LEFT:
      if(s.phase==WAIT_LEFT)startCapture(CAP_LEFT,"Capturing left tilt. Hold still.");
      break;
    case FINISH:
      if(s.phase==WAIT_FINAL)startCapture(CAP_FINAL,"Checking level and recalibrating gyro.");
      break;
    default:break;
  }
}
static void sensorTask(void *){
  Wire.begin(SDA_PIN,SCL_PIN);
  Wire.setClock(100000);Wire.setTimeOut(25);
  prefsOK=prefs.begin("droneimu",false);
  if(prefsOK && prefs.getBytesLength("axes")==sizeof imuAxisMap){
    prefs.getBytes("axes",&imuAxisMap,sizeof imuAxisMap);reuseMap=validMap(imuAxisMap);
  }
  s.q={1,0,0,0};s.connected=initIMU();
  if(s.connected)waiting(WAIT_LEVEL,reuseMap?"Saved axes found. Place level and calibrate.":"Place drone flat and calibrate level.");
  else waiting(ERROR_SENSOR,"IMU not found or unsupported identity. Check wiring.");
  beginScan();xQueueOverwrite(snapshots,&s);
  TickType_t tick=xTaskGetTickCount();
  uint32_t rateStart=millis(), rateCount=0, retryAt=millis();
  for(;;){
    Cmd c;
    while(xQueueReceive(commands,&c,0)==pdTRUE)command(c);
    if(!s.connected && millis()-retryAt>=1000){
      retryAt=millis();s.connected=initIMU();
      if(s.connected){
        failures=0;s.mapped=false;resetAttitude();
        waiting(WAIT_LEVEL,"IMU recovered. Place level and calibrate.");
      }
      tick=xTaskGetTickCount();
    }
    if(s.connected){
      V a,g;
      if(readIMU(a,g)){
        failures=0;s.rawA=a;s.rawG=g;s.sampleMs=millis();++rateCount;
        uint32_t now=micros();
        float dt=lastUs?(now-lastUs)*1e-6f:0.005f;
        lastUs=now;
        if(s.phase==CAP_LEVEL||s.phase==CAP_FRONT||s.phase==CAP_LEFT||s.phase==CAP_FINAL){
          stats.push(a,g);s.progress=uint8_t(100*stats.n/CAPTURE_N);
          if(stats.n>=CAPTURE_N)completeCapture();
        }
        if(s.phase==READY && s.mapped){
          s.bodyA=body(a,imuAxisMap);s.bodyG=body(g-bias,imuAxisMap);
          if(dt>0 && dt<=.050f){estimate(s.bodyA,s.bodyG,dt);runDemo(dt);}
          else resetDemo();
        }
      }else{
        resetDemo();
        ++s.errors;
        if(++failures>=5){
          s.connected=false;s.mapped=false;waiting(ERROR_SENSOR,"IMU communication lost. Motor outputs disabled.");
          retryAt=millis();
        }
      }
    }
    if(millis()-rateStart>=1000){
      s.hz=1000.0f*rateCount/(millis()-rateStart);rateStart=millis();rateCount=0;
    }
    // Probe at most one I2C address per sample, never during a capture.
    if(s.phase==WAIT_LEVEL||s.phase==WAIT_FRONT||s.phase==WAIT_LEFT||
       s.phase==WAIT_FINAL||s.phase==READY||s.phase==ERROR_SENSOR)scanOne();
    digitalWrite(RED_LED,s.connected&&s.phase==READY?LOW:HIGH);
    xQueueOverwrite(snapshots,&s);
    // Avoid catch-up bursts on an I2C timeout.
    if(xTaskGetTickCount()-tick>pdMS_TO_TICKS(5))tick=xTaskGetTickCount();
    vTaskDelayUntil(&tick,pdMS_TO_TICKS(5));
  }
}

static const char PAGE[] PROGMEM=R"HTML(<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Mini Drone | IMU Diagnostics</title>
<style>
:root{color-scheme:dark;font:15px system-ui,sans-serif;background:#101318;color:#e5e7eb}
body{max-width:920px;margin:0 auto;padding:18px}h1{font-size:24px;margin:0 0 4px}h2{font-size:15px;margin:0 0 12px}
small,.muted{color:#a6afbc}section{background:#191e25;border:1px solid #343b45;border-radius:8px;padding:16px;margin:14px 0}
button{background:#273340;color:#e9eef4;border:1px solid #526173;padding:10px 13px;border-radius:5px;cursor:pointer;min-height:44px}
button:disabled{opacity:.35;cursor:default}.actions{display:flex;flex-wrap:wrap;gap:8px}
.grid{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:12px}
.value{font:600 23px ui-monospace,monospace;display:block;line-height:1.5}.good{color:#6ee7a0}.bad{color:#ffad9f}
canvas{display:block;width:100%;height:300px;background:#10151c;border-radius:5px}
progress{width:100%;height:12px;accent-color:#79b9fb}pre{white-space:pre-wrap;font-size:13px}
#instruction{line-height:1.6}#status{overflow-wrap:anywhere}footer{color:#a6afbc;font-size:12px}
</style></head><body>
<h1>Mini Drone</h1><small>IMU diagnostics · PID and motor mixer dry run</small>
<section><div id="link" class="bad">Connecting…</div><p id="identity">IMU --</p><div id="status">Waiting for telemetry</div><p id="instruction"></p>
<progress id="progress" value="0" max="100"></progress><div id="pct" class="muted">0%</div>
<div class="actions" style="margin-top:12px"><button id="level">Calibrate level</button><button id="front">Capture front</button><button id="left">Capture left</button><button id="finish">Finish level</button><button id="remap">Remap axes</button></div></section>
<section><h2>3D attitude monitor</h2><canvas id="model"></canvas><p class="muted" id="modelstatus">Waiting for calibrated axes</p><div class="grid"><div>ROLL<span class="value" id="roll">--</span><small>Left up +</small></div><div>PITCH<span class="value" id="pitch">--</span><small>Nose up +</small></div><div>YAW<span class="value" id="yaw">--</span><small>Nose left +</small></div></div></section>
<section><h2>Virtual motor commands (simulation only)</h2>
<p id="simstatus" class="muted">Waiting for calibrated attitude. No motors are powered by this firmware.</p>
<div style="display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:12px">
<div> M1 · Front left <span class="value" id="m1">--</span><progress id="p1" max="100" value="0"></progress></div>
<div> M2 · Front right <span class="value" id="m2">--</span><progress id="p2" max="100" value="0"></progress></div>
<div> M3 · Rear left <span class="value" id="m3">--</span><progress id="p3" max="100" value="0"></progress></div>
<div> M4 · Rear right <span class="value" id="m4">--</span><progress id="p4" max="100" value="0"></progress></div>
</div>
<p class="muted">Fixed virtual base 50%. Tilt the drone gently, then hold it still and check that the lower side receives greater virtual thrust. This is not actual motor PWM or measured thrust.</p>
<div class="grid"><div>Roll correction<span class="value" id="cr">--</span></div><div>Pitch correction<span class="value" id="cp">--</span></div><div>Yaw correction<span class="value" id="cy">--</span></div></div>
</section>
<section><h2>Raw accelerometer (g)</h2><div class="grid"><div>AX<span id="ax" class="value">--</span></div><div>AY<span id="ay" class="value">--</span></div><div>AZ<span id="az" class="value">--</span></div></div></section>
<section><h2>Raw gyroscope (°/s)</h2><div class="grid"><div>GX<span id="gx" class="value">--</span></div><div>GY<span id="gy" class="value">--</span></div><div>GZ<span id="gz" class="value">--</span></div></div></section>
<section><h2>Body-coordinate readings</h2><div class="grid"><div>Front (X) <span id="bx" class="value">--</span></div><div>Left (Y) <span id="by" class="value">--</span></div><div>Up (Z) <span id="bz" class="value">--</span></div><div>GX corrected<span id="bgx" class="value">--</span></div><div>GY corrected<span id="bgy" class="value">--</span></div><div>GZ corrected<span id="bgz" class="value">--</span></div></div></section>
<section><h2>I2C diagnostics</h2><button id="scan">Scan I2C bus</button><pre id="scantext">Waiting…</pre><div id="rate" class="muted"></div></section>
<footer>Diagnostic mode only. Motor commands and camera streaming disabled. Yaw is relative and may drift. Remove propellers and isolate motor power.</footer>
<script>
const $=id=>document.getElementById(id);
const endpoints={level:'/calibrate',front:'/capture/front',left:'/capture/left',finish:'/capture/finish',remap:'/remap',scan:'/scan'};
for(const [id,url] of Object.entries(endpoints)) $(id).onclick=async()=>{try{const r=await fetch(url,{method:'POST'});if(!r.ok)throw Error(await r.text());}catch(e){$('status').textContent='Command failed: '+e.message;}};
const stepText=[
 '1. Put the drone on a flat surface. Click Calibrate level.',
 'Keep the drone completely still.',
 '2. Lift the front edge (M1 and M2) together, 25–45°. Hold it and click Capture front.',
 'Hold the front tilt without moving.',
 '3. Return to level, then lift the left edge (M1 and M3) together, 25–45°. Hold and click Capture left.',
 'Hold the left tilt without moving.',
 '4. Return to the original flat surface. Click Finish level.',
 'Keep the drone still on the flat surface.',
 'Ready. Tilt the physical drone and compare motor positions with the model.',
 'Check the MPU power, SDA and SCL.'];
let newest=null, online=false;
function fmt(v,n=2){return Number.isFinite(v)?v.toFixed(n):'--';}
function showVector(ids,arr){ids.forEach((id,i)=>$(id).textContent=fmt(arr?.[i]));}
function updateDemo(ok,d){
  $('simstatus').textContent=ok?'Dry run active · virtual commands only':'Paused · waiting for valid attitude (tilt within 50°)';
  for(let i=0;i<4;i++){
    const v=ok?100*d.virtual_motor[i]:0;
    $('m'+(i+1)).textContent=ok?fmt(v,1)+'%':'--';
    $('p'+(i+1)).value=v;
  }
  ['cr','cp','cy'].forEach((id,i)=>$(id).textContent=ok?fmt(100*d.correction[i],1)+'%':'--');
}
async function poll(){
 try{
  const r=await fetch('/data',{cache:'no-store',signal:typeof AbortSignal!=='undefined'&&AbortSignal.timeout?AbortSignal.timeout(2000):undefined});
  if(!r.ok)throw Error('HTTP '+r.status);
  const d=await r.json();newest=d;online=true;
  $('link').className=d.connected?'good':'bad';$('link').textContent=d.connected?'IMU: Connected':'IMU: Disconnected';
  $('identity').textContent='Sensor: '+d.sensor+' | I2C '+d.address+' | WHO_AM_I '+d.who;
  $('status').textContent=d.status;$('instruction').textContent=stepText[d.phase]||'';
  $('progress').value=d.progress;$('pct').textContent=d.progress+'%';
  const ready=d.connected&&d.ready&&d.age_ms<250;
  updateDemo(ready&&d.sim_ready,d);
  $('modelstatus').textContent=ready?'Body axes verified · front M1/M2 · left M1/M3':'Waiting for fresh calibrated attitude';
  ['roll','pitch','yaw'].forEach(k=>$(k).textContent=ready?fmt(d[k],1)+'°':'--');
  showVector(['ax','ay','az'],d.connected?d.raw_a:null);showVector(['gx','gy','gz'],d.connected?d.raw_g:null);
  showVector(['bx','by','bz'],ready?d.body_a:null);showVector(['bgx','bgy','bgz'],ready?d.body_g:null);
  $('level').disabled=!d.connected||![0,8].includes(d.phase);$('front').disabled=d.phase!==2||!d.connected;
  $('left').disabled=d.phase!==4||!d.connected;$('finish').disabled=d.phase!==6||!d.connected;
  $('remap').disabled=!d.connected;$('scantext').textContent=d.scan;
  $('rate').textContent=fmt(d.hz,0)+' samples/s · '+d.errors+' I2C read errors · sample age '+d.age_ms+' ms';
 }catch(e){
  updateDemo(false,null);
  online=false;$('link').className='bad';$('link').textContent='ESP32 connection lost';$('modelstatus').textContent='Telemetry unavailable';
  for(const id of ['roll','pitch','yaw','ax','ay','az','gx','gy','gz','bx','by','bz','bgx','bgy','bgz'])$(id).textContent='--';
  for(const id of ['level','front','left','finish','remap'])$(id).disabled=true;
 }finally{setTimeout(poll,100);}
}
function rotate(v,q){
 const [w,x,y,z]=q,[a,b,c]=v;
 const tx=2*(y*c-z*b),ty=2*(z*a-x*c),tz=2*(x*b-y*a);
 return [a+w*tx+y*tz-z*ty,b+w*ty+z*tx-x*tz,c+w*tz+x*ty-y*tx];
}
const cv=$('model'),ctx=cv.getContext('2d');
function draw(){
 const W=cv.clientWidth,H=cv.clientHeight,dp=Math.min(devicePixelRatio||1,2);
 if(cv.width!==Math.round(W*dp)||cv.height!==Math.round(H*dp)){cv.width=Math.round(W*dp);cv.height=Math.round(H*dp);}
 ctx.setTransform(dp,0,0,dp,0,0);ctx.clearRect(0,0,W,H);
 const r=online&&newest?.ready&&newest?.connected&&newest.age_ms<250;
 const q=r?newest.q:[1,0,0,0],scale=Math.min(W*.23,H*.30);
 // Body X forward, Y left, Z up. All geometry rotates with the same quaternion.
 function project(v,rot=true){let [x,y,z]=rot?rotate(v,q):v;return [W/2+scale*(.20*x-.98*y),H*.53+scale*(-.63*x-.13*y-.76*z)];}
 function stroke(a,b,color,width){a=project(a);b=project(b);ctx.beginPath();ctx.moveTo(...a);ctx.lineTo(...b);ctx.lineWidth=width;ctx.strokeStyle=color;ctx.stroke();}
 ctx.globalAlpha=r?1:.42;
 const motors=[{v:[1,1,0],n:'M1',c:'#6ee7a0'},{v:[1,-1,0],n:'M2',c:'#6ee7a0'},{v:[-1,1,0],n:'M3',c:'#94a3b8'},{v:[-1,-1,0],n:'M4',c:'#94a3b8'}];
 const body=[[-.34,-.31,0],[.34,-.31,0],[.34,.31,0],[-.34,.31,0]];
 motors.forEach(m=>stroke([0,0,0],m.v,'#516171',9));
 ctx.beginPath();body.map(v=>project(v)).forEach((p,i)=>i?ctx.lineTo(...p):ctx.moveTo(...p));ctx.closePath();ctx.fillStyle='#344759';ctx.fill();ctx.strokeStyle='#9aabbc';ctx.lineWidth=1.5;ctx.stroke();
 stroke([-.13,0,.035],[.75,0,.035],'#69db9a',3);
 stroke([.75,0,.035],[.48,.16,.035],'#69db9a',3);stroke([.75,0,.035],[.48,-.16,.035],'#69db9a',3);
 motors.forEach(m=>{
  ctx.beginPath();
  for(let i=0;i<=40;i++){const t=i*Math.PI/20;let p=project([m.v[0]+.32*Math.cos(t),m.v[1]+.32*Math.sin(t),.035]);i?ctx.lineTo(...p):ctx.moveTo(...p);}
  ctx.fillStyle='#142029';ctx.fill();ctx.strokeStyle=m.c;ctx.lineWidth=2;ctx.stroke();
  const p=project(m.v);ctx.fillStyle=m.c;ctx.font='bold 13px system-ui';ctx.textAlign='center';ctx.textBaseline='middle';ctx.fillText(m.n,...p);
 });
 let p=project([1.65,0,0]);ctx.fillStyle='#6ee7a0';ctx.font='bold 12px system-ui';ctx.textAlign='center';ctx.fillText('FRONT',...p);
 ctx.globalAlpha=1;requestAnimationFrame(draw);
}
poll();draw();
</script></body></html>)HTML";

static void sendData(){
  Snapshot d={};
  if(xQueuePeek(snapshots,&d,0)!=pdTRUE){server.send(503,"text/plain","IMU starting");return;}
  const char *sensor=d.who==0x70?"MPU6500":d.who==0x68?"MPU6050":"Unknown";
  char scanEsc[400];size_t j=0;
  for(size_t i=0;d.scan[i]&&j+3<sizeof scanEsc;i++){
    char c=d.scan[i];
    if(c=='\n'){scanEsc[j++]='\\';scanEsc[j++]='n';}
    else if(c=='"'||c=='\\'){scanEsc[j++]='\\';scanEsc[j++]=c;}
    else scanEsc[j++]=c;
  }
  scanEsc[j]=0;
  char buf[2000];
  snprintf(buf,sizeof buf,
    "{\"connected\":%s,\"ready\":%s,\"phase\":%u,\"progress\":%u,"
    "\"sensor\":\"%s\",\"address\":\"0x%02X\",\"who\":\"0x%02X\","
    "\"status\":\"%s\",\"scan\":\"%s\",\"hz\":%.1f,\"errors\":%lu,\"age_ms\":%lu,"
    "\"raw_a\":[%.4f,%.4f,%.4f],\"raw_g\":[%.3f,%.3f,%.3f],"
    "\"body_a\":[%.4f,%.4f,%.4f],\"body_g\":[%.3f,%.3f,%.3f],"
    "\"roll\":%.3f,\"pitch\":%.3f,\"yaw\":%.3f,\"q\":[%.6f,%.6f,%.6f,%.6f],"
    "\"sim_ready\":%s,\"virtual_motor\":[%.4f,%.4f,%.4f,%.4f],"
    "\"correction\":[%.4f,%.4f,%.4f],\"rate_target\":[%.3f,%.3f,%.3f]}",
    d.connected?"true":"false",d.mapped&&d.phase==READY?"true":"false",d.phase,d.progress,
    sensor,d.addr,d.who,d.status,scanEsc,d.hz,(unsigned long)d.errors,(unsigned long)(millis()-d.sampleMs),
    d.rawA.x,d.rawA.y,d.rawA.z,d.rawG.x,d.rawG.y,d.rawG.z,
    d.bodyA.x,d.bodyA.y,d.bodyA.z,d.bodyG.x,d.bodyG.y,d.bodyG.z,
    d.roll,d.pitch,d.yaw,d.q.w,d.q.x,d.q.y,d.q.z,
    d.simReady?"true":"false",d.virtualMotor[0],d.virtualMotor[1],d.virtualMotor[2],d.virtualMotor[3],
    d.correction[0],d.correction[1],d.correction[2],d.rateTarget[0],d.rateTarget[1],d.rateTarget[2]);
  server.sendHeader("Cache-Control","no-store");server.send(200,"application/json",buf);
}
static void sendCommand(Cmd c){
  if(xQueueSend(commands,&c,0)==pdTRUE)server.send(202,"text/plain","Queued");
  else server.send(503,"text/plain","Busy; retry");
}

void setup(){
  // Software cannot guarantee motor inactivity during ESP32 reset/boot.
  for(int p:MOTOR_PINS){pinMode(p,OUTPUT);digitalWrite(p,LOW);}
  pinMode(WHITE_LED,OUTPUT);digitalWrite(WHITE_LED,LOW);
  pinMode(RED_LED,OUTPUT);digitalWrite(RED_LED,HIGH);
  snapshots=xQueueCreate(1,sizeof(Snapshot));commands=xQueueCreate(4,sizeof(Cmd));
  if(!snapshots||!commands)return;
  // Dedicated higher-priority sensor task; the web loop remains independent.
  if(xTaskCreatePinnedToCore(sensorTask,"imu",6144,nullptr,2,nullptr,1)!=pdPASS)return;
  WiFi.mode(WIFI_AP);WiFi.setSleep(false);
  if(!WiFi.softAP(SSID,PASSWORD))return;
  server.on("/",HTTP_GET,[]{server.send_P(200,"text/html",PAGE);});
  server.on("/data",HTTP_GET,sendData);
  server.on("/scan",HTTP_GET,[]{Snapshot d={};if(xQueuePeek(snapshots,&d,0)==pdTRUE)server.send(200,"text/plain",d.scan);else server.send(503,"text/plain","Starting");});
  server.on("/scan",HTTP_POST,[]{sendCommand(SCAN);});
  server.on("/calibrate",HTTP_POST,[]{sendCommand(LEVEL);});
  server.on("/capture/front",HTTP_POST,[]{sendCommand(FRONT);});
  server.on("/capture/left",HTTP_POST,[]{sendCommand(LEFT);});
  server.on("/capture/finish",HTTP_POST,[]{sendCommand(FINISH);});
  server.on("/remap",HTTP_POST,[]{sendCommand(REMAP);});
  server.begin();
}
void loop(){server.handleClient();delay(2);}
