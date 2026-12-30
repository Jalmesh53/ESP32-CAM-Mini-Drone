// Experimental X quad. Remove props. Never power motors during flashing.
// Enable only after verifying load capacity, rotation, startup safety and tuning.
// Assumes M1 and M4 CW from above, M2 and M3 CCW. Each second bridge input grounded.
static constexpr bool ENABLE_PWM=true;
static constexpr int YAW_SIGN=1; // -1 if BOTH diagonals reversed
#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <ArduinoJson.h>
#include <Preferences.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <math.h>
#include <string.h>

static constexpr int SDA_PIN=13, SCL_PIN=14, WHITE_LED=4, RED_LED=33;
static constexpr int MOTOR_PINS[]={12,15,2,3}; // M1 FL, M2 FR, M3 RL, M4 RR

static constexpr char PASSWORD[]="Drone@05";
static constexpr char updatePass[]="Drone@05";
static constexpr char SSID[]="MiniDrone";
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
  bool controlReady;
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

#include <esp_camera.h>
#include <esp_system.h>
#include <esp_ota_ops.h>
#include <Update.h>
#include <freertos/semphr.h>

static SemaphoreHandle_t gate;
static bool cameraOK=false, maintenance=false, uploading=false, installed=false;
static const char *extraHeaders[]={"X-Bench","Authorization"};

static bool armed=false,pwmOK=false;
static uint32_t rebootAt=0,lastPacket=0,lastStep=0;
static float sticks[4]={},outputs[4]={};
static bool received=false;
static const char *reason="Boot";
static void zeroOutputs(const char *why){
  armed=false;received=false;reason=why;
  for(int i=0;i<4;i++){outputs[i]=0;if(pwmOK&&ENABLE_PWM)ledcWrite(4+i,0);}
}
static void watchdogTask(void*){
  for(;;){
    xSemaphoreTake(gate,portMAX_DELAY);
    if(armed&&(millis()-lastPacket>250||millis()-lastStep>30))zeroOutputs("Timeout");
    xSemaphoreGive(gate);
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}
static bool localPost(){
  if(server.header("X-Bench")=="1")return true;
  server.send(403,"text/plain","Use local controls");return false;
}
static bool initCamera(){
  camera_config_t c={};
  c.ledc_channel=LEDC_CHANNEL_0;c.ledc_timer=LEDC_TIMER_0;
  c.pin_pwdn=32;c.pin_reset=-1;c.pin_xclk=0;
  c.pin_sscb_sda=26;c.pin_sscb_scl=27;
  c.pin_d0=5;c.pin_d1=18;c.pin_d2=19;c.pin_d3=21;
  c.pin_d4=36;c.pin_d5=39;c.pin_d6=34;c.pin_d7=35;
  c.pin_vsync=25;c.pin_href=23;c.pin_pclk=22;
  c.xclk_freq_hz=20000000;c.pixel_format=PIXFORMAT_JPEG;
  c.frame_size=FRAMESIZE_QVGA;c.jpeg_quality=15;c.fb_count=1;
  c.fb_location=psramFound()?CAMERA_FB_IN_PSRAM:CAMERA_FB_IN_DRAM;
  return esp_camera_init(&c)==ESP_OK;
}
static SemaphoreHandle_t frameLock;
static size_t slotSize(){
  auto next=esp_ota_get_next_update_partition(nullptr);
  auto current=esp_ota_get_running_partition();
  return next&&current&&next->address!=current->address?next->size:0;
}
static bool adminOK(){return server.authenticate("admin",updatePass);}
static void updateChunk(){
  HTTPUpload &u=server.upload();
  if(u.status==UPLOAD_FILE_START){
    if(uploading){Update.abort();uploading=false;return;}
    if(!maintenance||installed||!adminOK()||server.header("X-Bench")!="1"||
       !u.filename.endsWith(".ino.bin")||!slotSize())return;
    uploading=Update.begin(UPDATE_SIZE_UNKNOWN,U_FLASH);
  }else if(uploading&&u.status==UPLOAD_FILE_WRITE){
    if(Update.write(u.buf,u.currentSize)!=u.currentSize){Update.abort();uploading=false;}
  }else if(uploading&&u.status==UPLOAD_FILE_END){
    installed=Update.end(true);uploading=false;
  }else if(uploading&&u.status==UPLOAD_FILE_ABORTED){
    Update.abort();uploading=false;
  }
}
static const char otaPage[] PROGMEM=R"OTA(
<meta name="viewport" content="width=device-width,initial-scale=1">
<h2>Maintenance - motor tests locked</h2>
<p>Isolate motor power. Choose the application .ino.bin only. Keep ESP32 power stable.</p>
<input type="file" id="bin" accept=".bin"><button id="upload">Upload</button>
<p id="msg"></p><button id="exit">Exit maintenance</button>
<script>
const post=(url,body)=>fetch(url,{method:'POST',headers:{'X-Bench':'1'},body});
document.querySelector('#upload').onclick=async()=>{
 const f=document.querySelector('#bin').files[0];if(!f)return;
 const data=new FormData();data.append('firmware',f);
 const msg=document.querySelector('#msg');msg.textContent='Uploading...';
 try{msg.textContent=await (await post('/firmware',data)).text()}catch{msg.textContent='Connection lost. Check board.'}
};
document.querySelector('#exit').onclick=async()=>{if((await post('/exit')).ok)location.href='/bench-ui'};
</script>)OTA";
static void installRoutes(){
  server.collectHeaders(extraHeaders,2);
  server.on("/update",HTTP_GET,[]{
    if(!adminOK()){server.requestAuthentication();return;}
    xSemaphoreTake(gate,portMAX_DELAY);if(armed){xSemaphoreGive(gate);server.send(409,"text/plain","Disarm first");return;}zeroOutputs("Maintenance");maintenance=true;xSemaphoreGive(gate);
    server.send_P(200,"text/html",otaPage);
  });
  server.on("/firmware",HTTP_POST,[]{
    if(!adminOK()){server.requestAuthentication();return;}
    if(installed){server.send(200,"text/plain","Success. Rebooting.");rebootAt=millis();}
    else server.send(400,"text/plain","Upload failed. Check firmware and partition.");
  },updateChunk);
  server.on("/exit",HTTP_POST,[]{
    if(!adminOK()){server.requestAuthentication();return;}if(!localPost())return;
    if(installed||uploading){server.send(409,"text/plain","Busy");return;}
    xSemaphoreTake(gate,portMAX_DELAY);maintenance=false;zeroOutputs("Disarmed");xSemaphoreGive(gate);
    server.send(200,"text/plain","Exited");
  });
}

#if defined(CONFIG_SCCB_HARDWARE_I2C_PORT1) && CONFIG_SCCB_HARDWARE_I2C_PORT1
static TwoWire &imuWire=Wire;
#else
static TwoWire &imuWire=Wire1;
#endif
static void setStatus(const char *msg){snprintf(s.status,sizeof s.status,"%s",msg);}
static bool writeReg(uint8_t a,uint8_t r,uint8_t v){
  imuWire.beginTransmission(a); imuWire.write(r); imuWire.write(v); return imuWire.endTransmission()==0;
}
static bool readRegs(uint8_t a,uint8_t r,uint8_t *out,uint8_t n){
  imuWire.beginTransmission(a); imuWire.write(r);
  if(imuWire.endTransmission(false)!=0) return false;
  if(imuWire.requestFrom(a,n)!=n){while(imuWire.available())imuWire.read();return false;}
  for(uint8_t i=0;i<n;i++)out[i]=imuWire.read();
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
// Units: angle in deg, rate in deg/s, controller output normalized.
struct RatePID {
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
    // Leak stored correction in this experimental controller.
    float trial=clip(i*(1.0f-dt*.5f)+ki*error*dt,-.04f,.04f);
    float sum=kp*error+trial-kd*derivative;
    if((sum>limit && error>0)||(sum< -limit && error<0)){
      trial=i*(1.0f-dt*.5f);
    }
    i=trial;
    return clip(kp*error+i-kd*derivative,-limit,limit);
  }
};
static RatePID ratePID[3]={};
static void resetRates(){
  s.controlReady=false;
  for(int k=0;k<3;k++){
    ratePID[k].reset();
    s.correction[k]=0;s.rateTarget[k]=0;
  }
}

static void regulate(float dt){
  xSemaphoreTake(gate,portMAX_DELAY);
  uint32_t now=millis();
  V g=s.bodyG;
  bool healthy=s.connected&&s.phase==READY&&s.mapped&&!failures&&dt>=.001f&&dt<.02f&&
    isfinite(s.roll+s.pitch+s.yaw+g.x+g.y+g.z)&&fabsf(s.roll)<45&&fabsf(s.pitch)<45&&
    fabsf(g.x)<470&&fabsf(g.y)<470&&fabsf(g.z)<470&&norm(s.bodyA)>.15f;
  if(armed&&(!healthy||maintenance||now-lastPacket>250||now-lastStep>30))
    zeroOutputs(healthy?"Timeout":"IMU or tilt limit");
  lastStep=now;
  if(!armed||sticks[0]<=.02f){
    resetRates();
    for(int i=0;i<4;i++){outputs[i]=0;if(ENABLE_PWM&&pwmOK)ledcWrite(i+4,0);}
  }else{
    // FLU coordinates. Right stick forward commands nose down, yaw right is clockwise.
    float t=sticks[0],scale=clip((t-.02f)/.20f,0,1);
    float r=scale*ratePID[0].step(4*(15*sticks[1]-s.roll),g.x,dt,false);
    float b=scale*ratePID[1].step(4*(15*sticks[2]+s.pitch),g.y,dt,false);
    float y=scale*YAW_SIGN*ratePID[2].step(-85*sticks[3],g.z,dt,true);
    float mix[]={r-b+y,-r-b-y,r+b-y,-r+b+y};
    float high=0,low=0;
    for(float v:mix){high=fmaxf(high,v);low=fminf(low,v);}
    float base=clip(t,-low,1-high);
    for(int i=0;i<4;i++){
      outputs[i]=clip(base+mix[i],0,1);
      if(ENABLE_PWM&&pwmOK)ledcWrite(4+i,lroundf(1023*outputs[i]));
    }
  }
  s.controlReady=healthy;
  xSemaphoreGive(gate);
}
static void resetAttitude(){resetRates();s.q={1,0,0,0};s.roll=s.pitch=s.yaw=0;lastUs=0;}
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
  imuWire.beginTransmission(scanAddress);
  if(imuWire.endTransmission()==0){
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
  imuWire.begin(SDA_PIN,SCL_PIN);
  imuWire.setClock(100000);imuWire.setTimeOut(25);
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
    float cycleDt=0;Cmd c;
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
        lastUs=now;cycleDt=dt;
        if(s.phase==CAP_LEVEL||s.phase==CAP_FRONT||s.phase==CAP_LEFT||s.phase==CAP_FINAL){
          stats.push(a,g);s.progress=uint8_t(100*stats.n/CAPTURE_N);
          if(stats.n>=CAPTURE_N)completeCapture();
        }
        if(s.phase==READY && s.mapped){
          s.bodyA=body(a,imuAxisMap);s.bodyG=body(g-bias,imuAxisMap);
          if(dt>0 && dt<=.050f){estimate(s.bodyA,s.bodyG,dt);}
          else resetRates();
        }
      }else{
        resetRates();
        ++s.errors;
        if(++failures>=5){
          s.connected=false;s.mapped=false;waiting(ERROR_SENSOR,"IMU communication lost. Motor outputs disabled.");
          retryAt=millis();
        }
      }
    }
    regulate(lastUs?(micros()-lastUs<5000?cycleDt:0):0);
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

static const char PAGE[] PROGMEM=R"HTML(
<meta name="viewport" content="width=device-width"><style>body{background:#151921;color:white;font:18px system-ui}button{padding:12px;margin:5px}</style>
<h3>IMU calibration</h3>Remove props. Keep level at boot. With saved axes press Level only. For new mapping raise the indicated side 25–45 degrees and hold still before each capture.
<p id="info"></p><div id="buttons"></div><a style="color:cyan" href="/update">Firmware update</a>
<script>
for(const [name,path] of Object.entries({Level:'calibrate',Front:'capture/front',Left:'capture/left',Finish:'capture/finish',Remap:'remap'})){
let b=document.createElement('button'); b.textContent=name;b.onclick=()=>fetch('/'+path,{method:'POST',headers:{'X-Bench':'1'}});buttons.append(b)}
setInterval(async()=>{let v=await(await fetch('/data')).json();document.getElementById('info').textContent=v.status+' '+v.progress+'%'},500)
</script>)HTML";
static void sendData(){
 Snapshot a={};xQueuePeek(snapshots,&a,0);
 char b[256];snprintf(b,sizeof b,"{\"status\":\"%s\",\"progress\":%u}",a.status,a.progress);
 server.send(200,"application/json",b);
}
static void sendCommand(Cmd c){
  if(!localPost())return;
  xSemaphoreTake(gate,portMAX_DELAY);
  bool blocked=armed||maintenance;
  xSemaphoreGive(gate);
  if(blocked){server.send(409,"text/plain","Disarm first");return;}
  if(xQueueSend(commands,&c,0)==pdTRUE)server.send(202,"text/plain","Queued");
  else server.send(503,"text/plain","Busy; retry");
}

static WebSocketsServer socketHub(81);
static WiFiServer streamServer(82);
static int pilot=-1;

static void onSocket(uint8_t id,WStype_t type,uint8_t *data,size_t len){
  if(type==WStype_CONNECTED){
    if(pilot>=0||len!=3||memcmp(data,"/ws",3)){socketHub.disconnect(id);return;}
    pilot=id;return;
  }
  if(pilot!=id)return;
  if(type==WStype_DISCONNECTED){
    pilot=-1;xSemaphoreTake(gate,portMAX_DELAY);zeroOutputs("Link lost");xSemaphoreGive(gate);return;
  }
  if(type!=WStype_TEXT||len>300)return;
  StaticJsonDocument<512> doc;
  if(deserializeJson(doc,data,len))return;
  const char *op=doc["type"]|"";
  bool arm=!strcmp(op,"arm_request"),stop=!strcmp(op,"disarm_request");
  xSemaphoreTake(gate,portMAX_DELAY);
  if(stop)zeroOutputs("Disarmed");
  else if(arm&&!armed){
    Snapshot a={};
    bool good=xQueuePeek(snapshots,&a,0)&&a.controlReady&&millis()-a.sampleMs<20&&
      fabsf(a.roll)<7&&fabsf(a.pitch)<7&&norm(a.bodyG)<8&&fabsf(norm(a.bodyA)-1)<.10f;
    if(!maintenance&&good&&received&&millis()-lastPacket<120&&sticks[0]<=.01f&&
       fabsf(sticks[1])+fabsf(sticks[2])+fabsf(sticks[3])<.1f&&(!ENABLE_PWM||pwmOK)&&!uxQueueMessagesWaiting(commands)){
      armed=true;reason=ENABLE_PWM?"PWM armed":"Preview armed";
    }else reason="Check IMU, throttle and link";
  }else if(!strcmp(op,"control")){
    const char *keys[]={"throttle","roll","pitch","yaw"};
    bool valid=true;
    for(int i=0;i<4;i++){
      float v=doc[keys[i]].as<float>();
      if(!doc[keys[i]].is<float>()||!isfinite(v)||v<(i?-1:0)||v>1)valid=false;
      sticks[i]=v;
    }
    if(!valid||(armed&&millis()-lastPacket>250))zeroOutputs("Invalid or late control");
    else{lastPacket=millis();received=true;}
  }
  bool ok=stop||armed;
  xSemaphoreGive(gate);
  if(arm||stop){
    char b[180];snprintf(b,sizeof b,"{\"type\":\"ack\",\"command\":\"%s\",\"success\":%s,\"message\":\"%s\"}",arm?"arm":"disarm",ok?"true":"false",ok?"Accepted":"Check level and controls");
    socketHub.sendTXT(id,b);
  }
}
static void sendLive(){
 static uint32_t last=0;
 if(pilot<0||millis()-last<100)return;
 last=millis();Snapshot a={};xQueuePeek(snapshots,&a,0);
 StaticJsonDocument<1024> out;
 xSemaphoreTake(gate,portMAX_DELAY);
 out["type"]="telemetry";out["armed"]=armed;out["imu_ready"]=a.controlReady&&millis()-a.sampleMs<30&&!maintenance;
 out["flight_mode"]=ENABLE_PWM?"ANGLE":"PREVIEW";out["reason"]=reason;
 out["battery_voltage"]=nullptr;out["wifi_rssi"]=nullptr;
 out["roll"]=a.roll;out["pitch"]=a.pitch;out["yaw"]=a.yaw;out["throttle"]=armed?sticks[0]:0;
 JsonArray motors=out.createNestedArray("motors");for(float v:outputs)motors.add(v*100);
 xSemaphoreGive(gate);
  char buf[512];size_t n=serializeJson(out,buf,sizeof buf);
  if(n<sizeof buf)socketHub.sendTXT((uint8_t)pilot,(uint8_t*)buf,n);
}
static bool videoAllowed(){
  xSemaphoreTake(gate,portMAX_DELAY);
  bool ok=cameraOK&&!maintenance;
  xSemaphoreGive(gate);return ok;
}
static void videoWorker(void*){
  for(;;){
    WiFiClient c=streamServer.available();
    if(!c){delay(30);continue;}
    c.setTimeout(1);
    char req[256]={};int n=0;uint32_t t=millis();bool complete=false,first=true;
    while(c.connected()&&millis()-t<1300){
      if(!c.available()){delay(2);continue;}
      int b=c.read();if(b<0)break;
      if(b=='\n'){
        if(first){
          if(strncmp(req,"GET /stream ",12)&&strncmp(req,"GET /stream?",12))break;
          first=false;
        }else if(n==0){complete=true;break;}
        n=0;
      }else if(b!='\r'){
        if(first&&n<255)req[n]=(char)b;
        ++n;
      }
    }
    if(complete&&videoAllowed()&&xSemaphoreTake(frameLock,0)){
      c.print("HTTP/1.1 200 OK\r\nAccess-Control-Allow-Origin: *\r\nCache-Control: no-store\r\nConnection: close\r\nContent-Type: multipart/x-mixed-replace; boundary=frame\r\n\r\n");
      while(c.connected()&&videoAllowed()){
        camera_fb_t *fb=esp_camera_fb_get();if(!fb)break;
        c.printf("--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n",(unsigned)fb->len);
        bool ok=c.write(fb->buf,fb->len)==fb->len;
        esp_camera_fb_return(fb);
        if(!ok)break;
        c.print("\r\n");delay(90);
      }
      xSemaphoreGive(frameLock);
    }else c.print("HTTP/1.1 503 Unavailable\r\nConnection: close\r\n\r\n");
    c.stop();delay(10);
  }
}
void setup(){
  // Software cannot guarantee motor inactivity during ESP32 reset/boot.
  for(int p:MOTOR_PINS){pinMode(p,OUTPUT);digitalWrite(p,LOW);}
  pinMode(WHITE_LED,OUTPUT);digitalWrite(WHITE_LED,LOW);
  pinMode(RED_LED,OUTPUT);digitalWrite(RED_LED,HIGH);
  gate=xSemaphoreCreateMutex();
  if(!gate)return;
  frameLock=xSemaphoreCreateMutex();
  if(ENABLE_PWM){
    pwmOK=true;
    for(int i=0;i<4;i++){
      if(!ledcSetup(i+4,16000,10))pwmOK=false;
      ledcWrite(i+4,0);
    }
    if(pwmOK)for(int i=0;i<4;i++)ledcAttachPin(MOTOR_PINS[i],4+i);
  }
  cameraOK=frameLock&&initCamera();
  if(xTaskCreatePinnedToCore(watchdogTask,"watchdog",4096,nullptr,4,nullptr,1)!=pdPASS)return;
  snapshots=xQueueCreate(1,sizeof(Snapshot));commands=xQueueCreate(4,sizeof(Cmd));
  if(!snapshots||!commands)return;
  // Dedicated higher-priority sensor task; the web loop remains independent.
  if(xTaskCreatePinnedToCore(sensorTask,"imu",6144,nullptr,2,nullptr,1)!=pdPASS)return;
  WiFi.mode(WIFI_AP);WiFi.setSleep(false);
  if(!WiFi.softAP(SSID,PASSWORD,1,false,1))return;
  server.on("/bench-ui",HTTP_GET,[]{server.send_P(200,"text/html",PAGE);});
  server.on("/data",HTTP_GET,sendData);
  server.on("/scan",HTTP_GET,[]{Snapshot d={};if(xQueuePeek(snapshots,&d,0)==pdTRUE)server.send(200,"text/plain",d.scan);else server.send(503,"text/plain","Starting");});
  server.on("/scan",HTTP_POST,[]{sendCommand(SCAN);});
  server.on("/calibrate",HTTP_POST,[]{sendCommand(LEVEL);});
  server.on("/capture/front",HTTP_POST,[]{sendCommand(FRONT);});
  server.on("/capture/left",HTTP_POST,[]{sendCommand(LEFT);});
  server.on("/capture/finish",HTTP_POST,[]{sendCommand(FINISH);});
  server.on("/remap",HTTP_POST,[]{sendCommand(REMAP);});
  installRoutes();server.on("/",HTTP_GET,[]{server.send_P(200,"text/html",PAGE);});server.begin();
  socketHub.begin();socketHub.onEvent(onSocket);
  if(cameraOK){
    streamServer.begin();
    xTaskCreatePinnedToCore(videoWorker,"video",6144,nullptr,1,nullptr,0);
  }
}
void loop(){server.handleClient();socketHub.loop();sendLive();if(installed&&rebootAt&&millis()-rebootAt>1300)ESP.restart();delay(2);}
