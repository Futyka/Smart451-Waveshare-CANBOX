/* Smart451 CANBOX Audi TT coolant test - CAN + Raise UART + phone GPS logger
 * Waveshare ESP32-S3, CAN GPIO15/16, 500 kbps, LISTEN ONLY.
 * All standard CAN data IDs, latest-frame snapshots at ~4 Hz.
 * Browser stores snapshots in IndexedDB; no fixed row count or ring overwrite.
 * GPS browser permission required; no coordinates stored or sent to ESP32.
 * UART TX GPIO1 / RX GPIO2, 38400 8N1. No CAN transmission or OBD requests.
 */
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <driver/twai.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>
#include <esp_system.h>
#include <esp_random.h>
#include <string.h>

WebServer server(80);
struct Frame {uint32_t ms, count; uint8_t dlc, data[8]; bool seen;};
static Frame latest[2048]={}, snapshot[2048]={};
static SemaphoreHandle_t lockFrames;
static bool canOK=false;
static uint32_t total=0, extended=0, bootId=0;
static int canError=0;

void canTask(void*) {
  twai_message_t m;
  for (;;) {
    if(twai_receive(&m,pdMS_TO_TICKS(20))!=ESP_OK) continue;
    if(m.rtr || m.data_length_code>8) continue;
    xSemaphoreTake(lockFrames,portMAX_DELAY);
    if(m.extd || m.identifier>=2048) {extended++;}
    else {Frame &f=latest[m.identifier]; f.ms=millis(); f.count++; f.dlc=m.data_length_code;
      memset(f.data,0,8); memcpy(f.data,m.data,f.dlc); f.seen=true; total++;}
    xSemaphoreGive(lockFrames);
  }
}
void sendSnapshot() {
  uint32_t now, count, ext;
  xSemaphoreTake(lockFrames,portMAX_DELAY);
  memcpy(snapshot,latest,sizeof(snapshot)); now=millis(); count=total; ext=extended;
  xSemaphoreGive(lockFrames);
  twai_status_info_t st={}; if(canOK) twai_get_status_info(&st);
  unsigned n=0; for(unsigned i=0;i<2048;i++) if(snapshot[i].seen && uint32_t(now-snapshot[i].ms)<=5000) n++;
  char line[128];
  server.sendHeader("Cache-Control","no-store");
  server.setContentLength(CONTENT_LENGTH_UNKNOWN); server.send(200,"text/plain; charset=utf-8","");
  snprintf(line,sizeof(line),"%lu,%lu,%d,%d,%lu,%lu,%lu,%lu,%u\n",(unsigned long)now,(unsigned long)bootId,canOK?1:0,canError,(unsigned long)count,(unsigned long)st.rx_missed_count,(unsigned long)st.rx_overrun_count,(unsigned long)ext,n);
  String chunk; chunk.reserve(1800); chunk+=line;
  for(unsigned i=0;i<2048;i++) {
    const Frame &f=snapshot[i]; if(!f.seen || uint32_t(now-f.ms)>5000) continue;
    char hex[17]={}; for(unsigned j=0;j<f.dlc;j++) snprintf(hex+2*j,3,"%02X",f.data[j]);
    snprintf(line,sizeof(line),"0x%03X,%u,%s,%lu,%lu\n",i,(unsigned)f.dlc,hex,(unsigned long)(now-f.ms),(unsigned long)f.count);
    chunk+=line; if(chunk.length()>1400){server.sendContent(chunk);chunk="";}
  }
  if(chunk.length()) server.sendContent(chunk); server.sendContent("");
}
// Smart 451 verified CAN decoding + Raise bridge. D0 = first data byte.
// Profile Audi TT: 26 proven; 7D/01 camera reactions proven; 41 tested in PQ,
// compatibility with TT must be checked. No reverse/illumination control packets.
#include <Preferences.h>
#include <math.h>
HardwareSerial hu(1);
Preferences prefs;
// Settings bits: 0 master, 1 steering, 2 lights, 3 doors, 4 telemetry,
// 5 prefix 7D, 6 prefix 41/01 and 41/03, 7 invert steer, 8 swap doors, 9 candidate outside temp, 10 invert handbrake,
// 11 low fuel test (5 L threshold), 12 alternate 7D engine/speed (Toyota layout),
// 13 independent A5 prefix for 41/02, matching recorded PQ dashboard tests.
// Bit 14 (16384): opt-in Smart 451 coolant test frame on Ainavi UART.
// Private diagnostic payload 41/03/F1, not a documented OEM command.
constexpr uint32_t COOLANT_TEST_FLAG=16384u;
constexpr uint32_t DEFAULT_CFG=1|2|4|8|16|32|128|512|1024|8192|COOLANT_TEST_FLAG;
struct Config {uint32_t flags=DEFAULT_CFG; float center=0, gain=1, fuelFactor=.003120192f, speedFactor=.0625f;};
static Config cfg;
struct BridgeState {uint32_t tx=0, ff=0, rx=0; int16_t steer=0; uint8_t lastCmd=0; char lastHex[64]={}, lastTelemetry[64]={}; uint32_t telemetryTx=0,telemetryBlocked=0,rpm7dTx=0,speed7dTx=0; double km=0,litres=0; uint32_t tripMs=0;};
static BridgeState bridge;
static bool uartTaskOK=false;
static uint32_t resetTripSeq=0;
constexpr uint16_t usedIds[]={0x0C2,0x328,0x212,0x608,0x308,0x412,0x408,0x418,0x423,0x200,0x1E1,0x210,0x443,0x23A,0x208,0x7E8};
enum {STEER,SPEED,RPM,TEMP,OIL,CLUSTER,FUEL,GEAR,BODY,HAND,BELT,PEDAL,CLIMATE,GEAR_RPM,WHEEL,OBD,NUM_FRAMES};
struct View {Frame f[NUM_FRAMES]; Config c; BridgeState b; uint32_t now,reset;};
// Explicit prototypes for Arduino preprocessing of user-defined types.
void getView(View& v);
bool good(const Frame& f,int n,uint32_t now,uint32_t age=1000);
uint16_t be16(const Frame& f,int i);
uint32_t odo(const Frame& f);
int16_t outsideTenths(const Frame& f);
float wheelAngle(const Frame& f);
int16_t steeringOut(const View& v);
void txRaise(uint8_t cmd,const uint8_t* p,uint8_t n,bool a5,BridgeState& b);
void saveConfig(const Config& c);
String nval(bool ok,double x,int d=1);
void getView(View& v){xSemaphoreTake(lockFrames,portMAX_DELAY);for(int i=0;i<NUM_FRAMES;i++)v.f[i]=latest[usedIds[i]];v.c=cfg;v.b=bridge;v.reset=resetTripSeq;v.now=millis();xSemaphoreGive(lockFrames);}
bool good(const Frame& f,int n,uint32_t now,uint32_t age){return f.seen&&f.dlc>=n&&uint32_t(now-f.ms)<=age;}
uint16_t be16(const Frame& f,int i){return (uint16_t(f.data[i])<<8)|f.data[i+1];}
uint32_t odo(const Frame& f){return (uint32_t(f.data[2])<<16)|(uint32_t(f.data[3])<<8)|f.data[4];}
int16_t outsideTenths(const Frame& f){return int16_t(int(f.data[4])*5-400);}
float wheelAngle(const Frame& f){uint16_t w=uint16_t(f.data[0])|(uint16_t(f.data[1])<<8);int32_t s=(w&0x8000)?-int32_t(w&0x7fff):int32_t(w);return s*.04375f;}
int16_t steeringOut(const View& v){float x=(wheelAngle(v.f[STEER])-v.c.center)*((v.c.flags&128)?-1.f:1.f)*v.c.gain;return (int16_t)lroundf(fmaxf(-540,fminf(540,x)));}
void putBE(uint8_t* p,uint16_t n){p[0]=n>>8;p[1]=n&255;}
void txRaise(uint8_t cmd,const uint8_t* p,uint8_t n,bool a5,BridgeState& b){uint8_t frame[24];size_t k=0;if(a5)frame[k++]=0xA5;frame[k++]=0x2E;frame[k++]=cmd;frame[k++]=n;uint8_t sum=cmd+n;for(int i=0;i<n;i++){frame[k++]=p[i];sum+=p[i];}frame[k++]=uint8_t(~sum);hu.write(frame,k);b.tx++;b.lastCmd=cmd;size_t pos=0;for(size_t i=0;i<k&&pos+3<sizeof(b.lastHex);i++)pos+=snprintf(b.lastHex+pos,sizeof(b.lastHex)-pos,"%02X%s",frame[i],i+1==k?"":" ");}
void bridgeTask(void*){
  BridgeState b;uint32_t last=millis(),fast=last,slow=last,reset=0;
  for(;;){View v;getView(v);uint32_t now=v.now,dt=now-last;last=now;auto& f=v.f;auto& c=v.c;
    if(reset!=v.reset){reset=v.reset;b.km=0;b.litres=0;b.tripMs=0;}
    bool speedOK=good(f[SPEED],2,now), fuelOK=good(f[TEMP],7,now), rpmOK=good(f[RPM],4,now);
    float speed=be16(f[SPEED],0)*c.speedFactor,rate=be16(f[TEMP],5)*c.fuelFactor;
    // Integrate only when all sources are fresh and no long scheduling gap.
    if(speedOK&&fuelOK&&rpmOK&&dt<=500&&(be16(f[RPM],2)>0||speed>0.1f)){b.km+=speed*dt/3600000.0;b.litres+=rate*dt/3600000.0;b.tripMs+=dt;}
    for(int i=0;i<256&&hu.available();i++){int x=hu.read();if(x==255)b.ff++;else b.rx++;}
    if(c.flags&1){
      if(now-fast>=100){fast=now;
        if((c.flags&2)&&good(f[STEER],2,now,500)){b.steer=steeringOut(v);uint16_t w=(uint16_t)b.steer;uint8_t p[]={uint8_t(w),uint8_t(w>>8)};txRaise(0x26,p,2,false,b);}
        if((c.flags&4)&&good(f[BODY],4,now,500)){uint8_t x=f[BODY].data[1], y=f[BODY].data[3]&3;uint8_t p[]={1,uint8_t(((x&1)?8:0)|((x&2)?16:0)|((x&4)?32:0)|(y==3?64:0)|((y&2)?128:0))};txRaise(0x7D,p,2,c.flags&32,b);}
        if((c.flags&8)&&good(f[BODY],3,now)&&good(f[HAND],1,now)&&good(f[BELT],4,now)&&(f[HAND].data[0]==0||f[HAND].data[0]==2)){
          uint8_t m=f[BODY].data[2]&7;if(c.flags&256)m=(m&4)|((m&1)<<1)|((m&2)>>1);
          uint8_t p[]={1,uint8_t((m&3)|((m&4)<<2)|(((f[HAND].data[0]==2)!=bool(c.flags&1024))?0x20:0)|((f[BELT].data[3]&4)?0x80:0))};txRaise(0x41,p,2,c.flags&64,b);
        }
      }
      if(now-slow>=250){slow=now;
        // 41/02: layout verified by PQ tests in RaiseVAG_UART_log.csv.
        // Ambient CAN 408 D4 * 0.5 - 40 is provisional; 68/69 matches 12/12.5 C.
        // A5 independent of door packets. No fake coolant-as-outside reading.
        if(c.flags&16){
          bool sources=speedOK&&rpmOK&&good(f[CLUSTER],6,now)&&good(f[FUEL],(c.flags&512)?5:1,now);
          if(sources){
            uint8_t p[13]={2};putBE(p+1,be16(f[RPM],2));putBE(p+3,(uint16_t)lroundf(fminf(65535,speed*100)));putBE(p+5,uint16_t(f[CLUSTER].data[5])*10);
            if(c.flags&512)putBE(p+7,(uint16_t)outsideTenths(f[FUEL])); // signed BE, 0.1 C
            uint32_t o=odo(f[CLUSTER]);p[9]=o>>16;p[10]=o>>8;p[11]=o;p[12]=(f[FUEL].data[0]+1)/2;
            txRaise(0x41,p,13,c.flags&8192,b);b.telemetryTx++;memcpy(b.lastTelemetry,b.lastHex,sizeof(b.lastTelemetry));
          }else b.telemetryBlocked++;
        }
        // Opt-in experimental 41/03/F1 telemetry: [F1, raw 0x608 D0, 60].
        // The 0x60 marker prevents treating a coincidental F1 frame as coolant.
        // Never modify 41/02 (RPM, fuel, outside temperature).
        if((c.flags&COOLANT_TEST_FLAG)&&good(f[TEMP],1,now)){
          const uint8_t rawCoolant=f[TEMP].data[0];
          if(rawCoolant>=40&&rawCoolant<=170){
            uint8_t p[]={0xF1,rawCoolant,0x60};
            txRaise(0x41,p,3,c.flags&8192,b);
          }
        }
        // Audi TT test profile: private Raise-framed Smart 451 data extensions.
        // These are not official Audi TT CANBOX signal identifiers. The Android
        // consumer must recognize F2/F3 explicitly; stock MCU may ignore them.
        // Controlled by the same experimental telemetry switch as F1.
        // F2 body/controls: [F2, gear 418 D0, body 423 D1/D2/D3,
        // brake 328 D5, reverse 412 D6, handbrake 200 D0].
        if((c.flags&COOLANT_TEST_FLAG)&&good(f[GEAR],1,now)&&good(f[BODY],4,now)
           &&good(f[SPEED],6,now)&&good(f[CLUSTER],7,now)&&good(f[HAND],1,now)){
          uint8_t p[]={0xF2,f[GEAR].data[0],f[BODY].data[1],f[BODY].data[2],
                       f[BODY].data[3],f[SPEED].data[5],f[CLUSTER].data[6],f[HAND].data[0]};
          txRaise(0x41,p,sizeof(p),c.flags&8192,b);
        }
        // F3 engine/aux: [F3, coolant 608 D0, IAT 608 D1,
        // voltage 412 D5, pedal 210 D2, blower 443 D0, fuel-rate 608 D5/D6].
        // Raw units deliberately preserved; no speculative conversion applied.
        if((c.flags&COOLANT_TEST_FLAG)&&good(f[TEMP],7,now)
           &&good(f[CLUSTER],6,now)&&good(f[PEDAL],3,now)&&good(f[CLIMATE],1,now)){
          uint8_t p[]={0xF3,f[TEMP].data[0],f[TEMP].data[1],f[CLUSTER].data[5],
                       f[PEDAL].data[2],f[CLIMATE].data[0],f[TEMP].data[5],f[TEMP].data[6]};
          txRaise(0x41,p,sizeof(p),c.flags&8192,b);
        }
        if((c.flags&2048)&&good(f[FUEL],1,now)){uint8_t p[]={3,uint8_t(f[FUEL].data[0]<=10?0x80:0)};txRaise(0x41,p,2,c.flags&64,b);}
        if(c.flags&4096){ // Optional Toyota-derived compatibility only, not verified Audi TT.
          if(rpmOK&&be16(f[RPM],2)<=16383){uint16_t w=be16(f[RPM],2)*4;uint8_t p[]={0x0A,uint8_t(w),uint8_t(w>>8)};txRaise(0x7D,p,3,c.flags&32,b);b.rpm7dTx++;}
          if(speedOK){uint16_t w=(uint16_t)lroundf(fminf(65535,speed*100));uint8_t p[]={3,uint8_t(w),uint8_t(w>>8),0,0};txRaise(0x7D,p,5,c.flags&32,b);b.speed7dTx++;}
        }
      }
    }else{fast=slow=now;}
    xSemaphoreTake(lockFrames,portMAX_DELAY);bridge=b;xSemaphoreGive(lockFrames);vTaskDelay(pdMS_TO_TICKS(10));
  }
}
void loadConfig(){prefs.begin("smart451final",false);cfg.flags=prefs.getUInt("flags",DEFAULT_CFG)&32767;
  // One-time migration: preserve calibration, master stop and other switches.
  // Enable tested A5 framing and ambient, restore telemetry; handbrake inversion per vehicle feedback.
  if(prefs.getUInt("schema",1)<2){cfg.flags|=16|512|1024|8192;cfg.flags&=~4096u;prefs.putUInt("flags",cfg.flags);prefs.putUInt("schema",2);}
  // Dedicated TT test build: turn on coolant on first boot after update,
  // while preserving the master UART STOP and all existing vehicle settings.
  if(prefs.getUInt("schema",1)<3){cfg.flags|=COOLANT_TEST_FLAG;prefs.putUInt("flags",cfg.flags);prefs.putUInt("schema",3);}
  cfg.center=prefs.getFloat("center",0);cfg.gain=prefs.getFloat("gain",1);cfg.speedFactor=prefs.getFloat("speed",.0625f);cfg.fuelFactor=prefs.getFloat("fuel",.003120192f);if(!isfinite(cfg.center)||fabsf(cfg.center)>540)cfg.center=0;if(!isfinite(cfg.gain)||cfg.gain<.1||cfg.gain>5)cfg.gain=1;if(!isfinite(cfg.speedFactor)||cfg.speedFactor<.01||cfg.speedFactor>.2)cfg.speedFactor=.0625f;if(!isfinite(cfg.fuelFactor)||cfg.fuelFactor<.0001||cfg.fuelFactor>.02)cfg.fuelFactor=.003120192f;}
void saveConfig(const Config& c){prefs.putUInt("flags",c.flags);prefs.putFloat("center",c.center);prefs.putFloat("gain",c.gain);prefs.putFloat("speed",c.speedFactor);prefs.putFloat("fuel",c.fuelFactor);}
bool parseNum(const char* name,float lo,float hi,float& x){if(!server.hasArg(name))return false;String s=server.arg(name);char* end;float y=strtof(s.c_str(),&end);if(end==s.c_str()||*end||!isfinite(y)||y<lo||y>hi)return false;x=y;return true;}
void handleConfig(){View v;getView(v);Config c=v.c;if(good(v.f[SPEED],2,v.now)&&be16(v.f[SPEED],0)*v.c.speedFactor>0.5){server.send(409,"text/plain","Opreste masina inainte de configurare");return;}float flags;if(!parseNum("flags",0,32767,flags)||flags!=floorf(flags)||!parseNum("center",-540,540,c.center)||!parseNum("gain",.1,5,c.gain)||!parseNum("speed",.01,.2,c.speedFactor)||!parseNum("fuel",.0001,.02,c.fuelFactor)){server.send(400,"text/plain","Setari invalide");return;}c.flags=(uint32_t)flags;xSemaphoreTake(lockFrames,portMAX_DELAY);cfg=c;xSemaphoreGive(lockFrames);saveConfig(c);server.send(200,"text/plain","OK");}
void handleStop(){xSemaphoreTake(lockFrames,portMAX_DELAY);cfg.flags&=~1u;Config c=cfg;xSemaphoreGive(lockFrames);saveConfig(c);server.send(200,"text/plain","UART STOP");}
void handleCenter(){View v;getView(v);if(!good(v.f[STEER],2,v.now,500)||!good(v.f[SPEED],2,v.now)||be16(v.f[SPEED],0)*v.c.speedFactor>0.5){server.send(409,"text/plain","Stationar cu CAN activ");return;}v.c.center=wheelAngle(v.f[STEER]);xSemaphoreTake(lockFrames,portMAX_DELAY);cfg=v.c;xSemaphoreGive(lockFrames);saveConfig(v.c);server.send(200,"text/plain","OK");}
void handleTripReset(){xSemaphoreTake(lockFrames,portMAX_DELAY);resetTripSeq++;xSemaphoreGive(lockFrames);server.send(200,"text/plain","OK");}
String nval(bool ok,double x,int d){return ok?String(x,d):String("null");}
String bval(bool ok,bool x){return ok?(x?"true":"false"):"null";}
void sendLive(){View v;getView(v);auto& f=v.f;auto& c=v.c;uint32_t now=v.now;String j="{";j.reserve(1800);
 bool sp=good(f[SPEED],2,now), fu=good(f[TEMP],7,now), tank=good(f[FUEL],1,now), body=good(f[BODY],4,now);float s=be16(f[SPEED],0)*c.speedFactor,rate=be16(f[TEMP],5)*c.fuelFactor;
 j+="\"outside\":"+nval(good(f[FUEL],5,now),outsideTenths(f[FUEL])/10.0,1)+",\"outsideRaw\":"+nval(good(f[FUEL],5,now),f[FUEL].data[4],0)+",\"speed\":"+nval(sp,s,2)+",\"mph\":"+nval(sp,s/1.609344f,2)+",\"rpm\":"+nval(good(f[RPM],4,now),be16(f[RPM],2),0)+",\"coolant\":"+nval(good(f[TEMP],1,now),int(f[TEMP].data[0])-40,0)+",\"iat\":"+nval(good(f[TEMP],2,now),int(f[TEMP].data[1])-40,0)+",\"oil\":"+nval(good(f[OIL],6,now),int(f[OIL].data[5])-40,0)+",\"rate\":"+nval(fu,rate,4)+",\"instant\":"+nval(sp&&fu&&s>=1,s>=1?rate*100/s:0,2)+",\"tank\":"+nval(tank,f[FUEL].data[0]*.5)+",\"battery\":"+nval(good(f[CLUSTER],6,now),f[CLUSTER].data[5]*.1)+",\"odo\":"+nval(good(f[CLUSTER],5,now),odo(f[CLUSTER]),0)+",\"angle\":"+nval(good(f[STEER],2,now,500),steeringOut(v),0)+",\"pedal\":"+nval(good(f[PEDAL],3,now),fminf(100,f[PEDAL].data[2]*.4f));
 String g="--";if(good(f[GEAR],1,now)){uint8_t x=f[GEAR].data[0];if(x>=1&&x<=5)g="A"+String(x);else if(x>='1'&&x<='5')g="M"+String(x-'0');else if(x=='R'||x=='N')g=String((char)x);}j+=",\"gear\":\""+g+"\"";
 j+=",\"reverse\":"+bval(good(f[CLUSTER],7,now),f[CLUSTER].data[6]&32)+",\"hand\":"+bval(good(f[HAND],1,now)&&(f[HAND].data[0]==0||f[HAND].data[0]==2),f[HAND].data[0]==2)+",\"brake\":"+bval(good(f[SPEED],6,now)&&((f[SPEED].data[5]&0xe0)==0xa0||(f[SPEED].data[5]&0xe0)==0xc0),(f[SPEED].data[5]&0xe0)==0xa0)+",\"belt\":"+bval(good(f[BELT],4,now),!(f[BELT].data[3]&4));
 j+=",\"rightDoor\":"+bval(body,f[BODY].data[2]&1)+",\"leftDoor\":"+bval(body,f[BODY].data[2]&2)+",\"trunk\":"+bval(body,f[BODY].data[2]&4)+",\"left\":"+bval(body,f[BODY].data[1]&2)+",\"right\":"+bval(body,f[BODY].data[1]&1)+",\"position\":"+bval(body,f[BODY].data[3]&2)+",\"low\":"+bval(body,(f[BODY].data[3]&3)==3)+",\"high\":"+bval(body,f[BODY].data[1]&4)+",\"wiper\":"+bval(body,f[BODY].data[2]&8)+",\"wiperHigh\":"+bval(body,f[BODY].data[2]&16)+",\"fan\":"+bval(good(f[CLIMATE],1,now),f[CLIMATE].data[0]&128);
 double avg=v.b.km>=.1?v.b.litres*100/v.b.km:0;j+=",\"tripKm\":"+String(v.b.km,3)+",\"tripFuel\":"+String(v.b.litres,4)+",\"average\":"+nval(v.b.km>=.1,avg,2)+",\"range\":"+nval(tank&&v.b.km>=1&&avg>.1,avg>.1?f[FUEL].data[0]*.5*100/avg:0,0)+",\"tripSec\":"+String(v.b.tripMs/1000)+",\"flags\":"+String(c.flags)+",\"center\":"+String(c.center,4)+",\"gain\":"+String(c.gain,4)+",\"speedFactor\":"+String(c.speedFactor,7)+",\"fuelFactor\":"+String(c.fuelFactor,9)+",\"tx\":"+String(v.b.tx)+",\"ff\":"+String(v.b.ff)+",\"rx\":"+String(v.b.rx)+",\"telemetryTx\":"+String(v.b.telemetryTx)+",\"telemetryBlocked\":"+String(v.b.telemetryBlocked)+",\"rpm7dTx\":"+String(v.b.rpm7dTx)+",\"speed7dTx\":"+String(v.b.speed7dTx)+",\"lastTelemetry\":\""+String(v.b.lastTelemetry)+"\",\"last\":\""+String(v.b.lastHex)+"\",\"uartOK\":"+String(uartTaskOK?"true":"false")+"}";server.sendHeader("Cache-Control","no-store");server.send(200,"application/json",j);
}

const char PAGE[] PROGMEM=R"GPSWEB(<!doctype html><html lang="ro"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Smart451 CANBOX final v1.1</title><style>
body{font:16px system-ui,sans-serif;background:#111827;color:#e5e7eb;max-width:720px;margin:auto;padding:14px}h2,h3{margin:6px 0 10px}section{background:#202c40;border-radius:12px;padding:14px;margin:12px 0}button,select{font:inherit;padding:12px;border-radius:8px;margin:4px 2px;border:0}button{background:#2563eb;color:white}button:disabled{opacity:.45}.green{background:#15803d}.red{background:#b91c1c}.big{font-size:54px;font-weight:700;color:#86efac}small{color:#c2cbd8}#warning,#error{color:#facc15;white-space:pre-wrap}#state{font-weight:700}pre{white-space:pre-wrap;max-height:220px;overflow:auto;font-size:12px}select{max-width:100%}label{display:block;margin-top:8px}a{color:#93c5fd}
</style></head><body>
<h2>Smart 451 • CANBOX final v1.1</h2><small>CAN 500 kbps • listen-only • toate ID-urile standard • snapshot ~250 ms</small>
<section><h3>CANBOX • monitor live</h3><div id="tiles" style="display:grid;grid-template-columns:repeat(auto-fit,minmax(135px,1fr));gap:8px"></div><p id="uartStatus">UART --</p><pre id="lastUART"></pre><button class="red" id="uartStop">STOP UART</button><button id="resetTrip">Reset trip</button><small>Trip estimat de la pornire/reset; nu se salveaza la oprirea ESP32. Datele lipsa sau expirate apar --. Nu folositi camera drept substitut pentru observare directa.</small></section>
<section><h3>Configurare UART si calibrare</h3><div id="switches"></div><label>Centru volan (grade) <input id="center" type="number" step="0.001"></label><label>Gain volan <input id="gain" type="number" step="0.01"></label><label>Factor viteza <input id="speedFactor" type="number" step="0.000001"></label><label>Factor consum <input id="fuelFactor" type="number" step="0.000000001"></label><button id="applyCfg">APLICA + SALVEAZA</button><button id="zeroWheel">Calibreaza centru (stationar)</button><p id="cfgMsg"></p><small>26: fara A5, confirmat. 7D/01: A5 implicit, semnalizari testate; luminile din decodarea APK. 41: format PQ testat anterior, compatibilitate TT de validat. Exterior: CAN 408 D4 x 0.5 - 40, candidat de verificat; 41/02 transmite implicit aceasta temperatura, nu coolant. Daca optiunea Exterior este oprita, campul este 0 (placeholder). Prefixul A5 pentru 41/02 este separat de 41/01 si 41/03. Reverse si iluminare raman pe Pioneer; 24/25/40 nu sunt trimise.</small></section>

<section><small>Viteza GPS (km/h)</small><div class="big" id="speed">--</div><div id="gpsInfo">GPS oprit</div><button id="gpsBtn">Activeaza GPS</button><p id="warning"></p><small>Viteza raportata de telefon, fara coordonate salvate. Valorile indisponibile raman goale, nu devin zero.</small></section>
<section><h3>Jurnal automat pe telefon</h3><div id="state">STOP</div><p id="stats">--</p><p id="can">Conectare CAN...</p><button class="green" id="start">START LOG</button><button class="red" id="stop" disabled>STOP LOG</button><button id="mark" disabled>MARCAJ</button><label>Sesiuni salvate <select id="sessions"></select></label><button id="export">EXPORT CSV</button><button class="red" id="delete">Sterge sesiunea selectata</button><p id="storage">--</p><p id="error"></p><small>Salvare automata la fiecare esantion in IndexedDB, fara limita fixa de randuri. Tine pagina deschisa, ecranul aprins si Wi-Fi conectat. Nu folosi modul incognito. Opreste si exporta la final. Interfata se opereaza numai stationar sau de un pasager.</small></section>
<section><h3>CAN LIVE</h3><pre id="preview">--</pre></section>
<script>
'use strict';
const $=id=>document.getElementById(id), PERIOD=250, GPS_MAX_AGE=3500;
let db,session=null,running=false,working=false,transition=false,exporting=false,watch=null,wake=null,gpsHistory=[],gpsError='GPS oprit',pendingMark='',lastSnap=null,failures=0;
const fmt=(x,n=1)=>Number.isFinite(x)?x.toFixed(n):'--';
function err(s){$('error').textContent=s;}
function request(r){return new Promise((resolve,reject)=>{r.onsuccess=()=>resolve(r.result);r.onerror=()=>reject(r.error);});}
function openDB(){return new Promise((resolve,reject)=>{const r=indexedDB.open('Smart451CanGpsLoggerV1',1);r.onupgradeneeded=()=>{const d=r.result;d.createObjectStore('sessions',{keyPath:'id'});const s=d.createObjectStore('samples',{keyPath:['sid','seq']});s.createIndex('sid','sid');};r.onsuccess=()=>resolve(r.result);r.onerror=()=>reject(r.error);});}
function transaction(stores,mode,fn){return new Promise((resolve,reject)=>{const t=db.transaction(stores,mode);t.oncomplete=()=>resolve();t.onerror=()=>reject(t.error||Error('IndexedDB error'));t.onabort=()=>reject(t.error||Error('IndexedDB abort'));try{fn(t);}catch(e){try{t.abort();}catch(_){}reject(e);}});}
async function saveSession(s){await transaction(['sessions'],'readwrite',t=>t.objectStore('sessions').put(s));}
async function refreshSessions(preferred){const old=preferred||$('sessions').value;const all=await request(db.transaction('sessions').objectStore('sessions').getAll());all.sort((a,b)=>b.start-a.start);const sel=$('sessions');sel.replaceChildren();for(const s of all){const o=document.createElement('option');o.value=s.id;o.textContent=new Date(s.start).toLocaleString()+' | '+s.count+' samples'+(s.active?' | activ':'');sel.appendChild(o);}if(all.some(s=>s.id===old))sel.value=old;return all;}
function buttons(){ $('start').disabled=!db||running||transition||exporting;$('stop').disabled=!running||transition||exporting;$('mark').disabled=!running||transition||exporting;$('export').disabled=!db||running||transition||exporting;$('delete').disabled=!db||running||transition||exporting; }
function gpsStart(){if(watch!==null)return;if(!window.isSecureContext){gpsError='GPS blocat: pagina HTTP nu este secure context.';showGPS();return;}if(!navigator.geolocation){gpsError='Geolocation indisponibil.';showGPS();return;}gpsError='Asteptare GPS / permisiune...';watch=navigator.geolocation.watchPosition(p=>{const c=p.coords;const speed=Number.isFinite(c.speed)&&c.speed>=0?c.speed*3.6:null;gpsHistory.push({ts:p.timestamp,received:Date.now(),speed,accuracy:Number.isFinite(c.accuracy)?c.accuracy:null});if(gpsHistory.length>60)gpsHistory.shift();gpsError=speed===null?'Telefonul nu furnizeaza viteza in acest fix.':'GPS activ';showGPS();},e=>{gpsError='GPS: '+e.message;if(e.code===1&&watch!==null){navigator.geolocation.clearWatch(watch);watch=null;}showGPS();},{enableHighAccuracy:true,maximumAge:0,timeout:15000});showGPS();}
function gpsAt(t){let g=null;for(const fix of gpsHistory){if(fix.ts<=t&&(!g||fix.ts>=g.ts))g=fix;}return g?{...g,age:t-g.ts,valid:t-g.ts<=GPS_MAX_AGE&&g.speed!==null}:null;}
function showGPS(){const g=gpsAt(Date.now());$('speed').textContent=g&&g.valid?fmt(g.speed):'--';$('gpsInfo').textContent=gpsError+(g?' | age '+fmt(g.age/1000,1)+' s | precizie pozitie '+fmt(g.accuracy)+' m':'');}
async function holdScreen(){try{if(running&&document.visibilityState==='visible'&&navigator.wakeLock&&(!wake||wake.released))wake=await navigator.wakeLock.request('screen');}catch(_){} }
document.addEventListener('visibilitychange',()=>{if(document.visibilityState==='visible')holdScreen();});
async function showStorage(){try{if(navigator.storage&&navigator.storage.estimate){const e=await navigator.storage.estimate();$('storage').textContent='Stocare browser: '+fmt(e.usage/1048576,2)+' MB / '+fmt(e.quota/1048576,0)+' MB (estimare).';}}catch(_){} }
async function startLog(){if(!db||running||transition||exporting)return;transition=true;buttons();try{gpsStart();session={id:Date.now()+'-'+Math.random().toString(36).slice(2),start:Date.now(),count:0,rows:0,active:true};await saveSession(session);running=true;pendingMark='START';await refreshSessions(session.id);holdScreen();if(navigator.storage&&navigator.storage.persist)navigator.storage.persist().catch(()=>{});err('');}catch(e){running=false;err('Start esuat: '+e.message);}finally{transition=false;buttons();}}
async function stopLog(){if(!running||transition||exporting)return;transition=true;running=false;buttons();try{while(working)await new Promise(r=>setTimeout(r,40));session.active=false;session.end=Date.now();await saveSession(session);if(wake){await wake.release().catch(()=>{});wake=null;}await refreshSessions(session.id);await showStorage();}catch(e){err('Stop: '+e.message);}finally{transition=false;buttons();}}
function parseSnapshot(s){const lines=s.trim().split('\n');const h=lines.shift().split(',').map(Number);if(h.length!==9||h.some(x=>!Number.isFinite(x)))throw Error('Header CAN invalid');const rows=lines.filter(Boolean).map(x=>x.split(','));if(rows.length!==h[8]||rows.some(r=>r.length!==5||!/^0x[0-9A-F]{3}$/.test(r[0])||!/^\d+$/.test(r[1])||Number(r[1])>8||r[2].length!==Number(r[1])*2||!/^[0-9A-F]*$/.test(r[2])||!/^\d+$/.test(r[3])||!/^\d+$/.test(r[4])))throw Error('Snapshot incomplet');return {h,rows};}
async function poll(){const begun=performance.now();try{const t0=Date.now();const controller=new AbortController();const timeout=setTimeout(()=>controller.abort(),2500);let parsed;try{const r=await fetch('/snapshot',{cache:'no-store',signal:controller.signal});if(!r.ok)throw Error('HTTP '+r.status);parsed=parseSnapshot(await r.text());}finally{clearTimeout(timeout);}const t1=Date.now(), mid=Math.round((t0+t1)/2),{h,rows}=parsed;const g=gpsAt(mid);lastSnap={h,rows};$('can').textContent=(h[2]?'CAN LIVE':'CAN ERROR '+h[3])+' | ID '+h[8]+' | cadre '+h[4]+' | pierdute driver '+h[5]+' / overrun '+h[6]+' | RTT '+(t1-t0)+' ms';$('preview').textContent=rows.map(r=>r[0]+'  '+r[2].match(/../g)?.join(' ')+'  age '+r[3]+' ms').join('\n');if(running&&session){working=true;const s=session, mark=pendingMark;pendingMark='';const sample={sid:s.id,seq:s.count+1,time:mid,rtt:t1-t0,h,rows,g,mark,failures};const next={...s,count:s.count+1,rows:s.rows+Math.max(rows.length,1)};try{await transaction(['sessions','samples'],'readwrite',t=>{t.objectStore('samples').put(sample);t.objectStore('sessions').put(next);});session=next;failures=0;}catch(e){running=false;err('SALVARE OPRITA: '+e.message+'; exporta datele deja salvate.');try{session.active=false;await saveSession(session);}catch(_){}buttons();}finally{working=false;}}}catch(e){failures++;$('can').textContent='CAN / Wi-Fi indisponibil: '+e.message+' | incerc din nou automat';}finally{showGPS();$('state').textContent=running?'RECORDING • autosave':'STOP';$('stats').textContent=session?session.count+' snapshots | '+session.rows+' randuri | '+fmt((Date.now()-session.start)/60000,1)+' min de la start':'Nicio sesiune activa';setTimeout(poll,Math.max(20,PERIOD-(performance.now()-begun)));}}
const HEADER='session,sample_seq,phone_epoch_ms,esp_boot_id,esp_ms,http_rtt_ms,gps_fix_epoch_ms,gps_age_ms,gps_kmh,gps_valid,gps_position_accuracy_m,can_id,dlc,can_hex,can_age_ms,can_rx_count,can_total,can_rx_missed,can_rx_overrun,extended_ignored,poll_failures,mark\r\n';
function sampleCSV(s){const h=s.h,g=s.g;const prefix=[s.sid,s.seq,s.time,h[1],h[0],s.rtt,g?.ts??'',g?.age??'',g&&g.valid?g.speed.toFixed(4):'',g&&g.valid?1:0,g?.accuracy??''];const suffix=[h[4],h[5],h[6],h[7],s.failures,s.mark];return (s.rows.length?s.rows:[['','','','','']]).map(r=>[...prefix,...r,...suffix].join(',')).join('\r\n')+'\r\n';}
async function exportLog(){if(!db||running||transition||exporting)return;const id=$('sessions').value;if(!id){err('Nu exista sesiuni salvate.');return;}exporting=true;buttons();try{const parts=[HEADER];let buffer='',n=0;await new Promise((resolve,reject)=>{const t=db.transaction('samples');const q=t.objectStore('samples').index('sid').openCursor(IDBKeyRange.only(id));q.onsuccess=()=>{const c=q.result;if(!c){if(buffer)parts.push(buffer);return;}buffer+=sampleCSV(c.value);n++;if(buffer.length>=262144){parts.push(buffer);buffer='';}c.continue();};q.onerror=()=>reject(q.error);t.oncomplete=resolve;t.onabort=()=>reject(t.error);});const blob=new Blob(parts,{type:'text/csv;charset=utf-8'});const url=URL.createObjectURL(blob),a=document.createElement('a');a.href=url;a.download='Smart451_CAN_GPS_'+id+'.csv';document.body.appendChild(a);a.click();a.remove();setTimeout(()=>URL.revokeObjectURL(url),60000);err('Export: '+n+' snapshots, '+fmt(blob.size/1048576,2)+' MB.');}catch(e){err('Export esuat: '+e.message);}finally{exporting=false;buttons();}}
async function deleteLog(){if(!db||running||transition||exporting)return;const id=$('sessions').value;if(!id||!confirm('Stergi definitiv aceasta sesiune?'))return;transition=true;buttons();try{await transaction(['sessions','samples'],'readwrite',t=>{t.objectStore('sessions').delete(id);const q=t.objectStore('samples').index('sid').openCursor(IDBKeyRange.only(id));q.onsuccess=()=>{const c=q.result;if(c){c.delete();c.continue();}};});if(session?.id===id)session=null;await refreshSessions();await showStorage();}catch(e){err('Stergere esuata: '+e.message);}finally{transition=false;buttons();}}
$('gpsBtn').onclick=gpsStart;$('start').onclick=startLog;$('stop').onclick=stopLog;$('export').onclick=exportLog;$('delete').onclick=deleteLog;$('mark').onclick=()=>{pendingMark='MARK';err('Marcaj programat pentru urmatorul snapshot.');};
async function init(){buttons();if(!window.isSecureContext)$('warning').textContent='HTTP local: GPS poate fi blocat. In Chrome, daca optiunea exista, adauga http://192.168.4.1 la chrome://flags/#unsafely-treat-insecure-origin-as-secure si relanseaza Chrome. Activeaza numai pentru acest IP si dezactiveaza dupa test.';try{db=await openDB();const all=await refreshSessions();session=all.find(s=>s.active)||all[0]||null;if(session?.active){running=true;pendingMark='RESUME';gpsStart();holdScreen();}await showStorage();}catch(e){err('Stocare indisponibila: '+e.message);}buttons();poll();setInterval(showStorage,15000);}
init();
const fields=[['speed','Viteza','km/h'],['mph','Viteza','mph'],['rpm','Turatie','RPM'],['coolant','Racire','°C'],['outside','Exterior (candidat)','°C'],['outsideRaw','Exterior RAW 408 D4',''],['iat','Admisie','°C'],['oil','Ulei (candidat)','°C'],['rate','Consum instant','L/h'],['instant','Consum instant','L/100 km'],['tank','Rezervor','L'],['battery','Baterie','V'],['odo','Kilometraj','km'],['gear','Treapta',''],['angle','Volan UART','°'],['pedal','Acceleratie','%'],['tripKm','Trip','km'],['tripFuel','Trip consum','L'],['average','Consum mediu','L/100 km'],['range','Autonomie estimata','km'],['tripSec','Trip timp','s'],['reverse','Reverse',''],['hand','Frana mana',''],['brake','Frana pedala',''],['belt','Centura cuplata',''],['rightDoor','Usa dreapta',''],['leftDoor','Usa stanga',''],['trunk','Portbagaj',''],['left','Semnal stanga',''],['right','Semnal dreapta',''],['position','Pozitii',''],['low','Faza scurta',''],['high','Faza lunga',''],['wiper','Stergator',''],['wiperHigh','Stergator rapid',''],['fan','Ventilator','']];
const opts=['UART automat','26 Directie','7D/01 Lumini si semnalizare','41/01 Usi + frana mana + centura (PQ)','41/02 Telemetrie (PQ)','Prefix A5 pentru 7D','Prefix A5 pentru 41/01 + 41/03','Inverseaza volan','Inverseaza usile stanga/dreapta','Exterior 408 D4 (candidat) in 41/02','Inverseaza frana mana UART','TEST: avertizare rezervor <= 5 L','TEST: 7D/0A RPM + 7D/03 viteza (Toyota)','Prefix A5 pentru 41/02 (test PQ confirmat)','TEST: 41/03/F1 temperatura apa (CAN 608 D0)'];
for(let [k,l,u] of fields){let d=document.createElement('div');d.style.cssText='background:#101827;padding:8px;border-radius:8px';let a=document.createElement('small');a.textContent=l;let b=document.createElement('div');b.id='val_'+k;b.textContent='--';b.style.fontWeight='bold';d.append(a,b);$('tiles').append(d)}
opts.forEach((label,i)=>{let l=document.createElement('label');let a=document.createElement('input');a.type='checkbox';a.id='flag'+i;l.append(a,document.createTextNode(' '+label));$('switches').append(l)});
let cfgLoaded=false;function loadCfg(s){opts.forEach((_,i)=>$('flag'+i).checked=!!(s.flags&(1<<i)));for(let k of ['center','gain','speedFactor','fuelFactor'])$(k).value=s[k];cfgLoaded=true;}
async function postCfg(path,params){try{let r=await fetch(path,{method:'POST',body:params?new URLSearchParams(params):undefined});if(!r.ok)throw Error(await r.text());$('cfgMsg').textContent=await r.text();cfgLoaded=false;}catch(e){$('cfgMsg').textContent=String(e)}}
$('applyCfg').onclick=()=>{let flags=opts.reduce((m,_,i)=>m|($('flag'+i).checked?1<<i:0),0);postCfg('/config',{flags,center:$('center').value,gain:$('gain').value,speed:$('speedFactor').value,fuel:$('fuelFactor').value})};$('uartStop').onclick=()=>postCfg('/uartstop');$('zeroWheel').onclick=()=>postCfg('/center');$('resetTrip').onclick=()=>{if(confirm('Reset trip?'))postCfg('/tripreset')};
async function livePoll(){try{let r=await fetch('/live',{cache:'no-store',signal:AbortSignal.timeout(2000)});if(!r.ok)throw Error('HTTP');let s=await r.json();if(!cfgLoaded)loadCfg(s);for(let [k,l,u] of fields){let x=s[k],b=$('val_'+k);b.textContent=x==null?'--':typeof x==='boolean'?(x?'ON':'OFF'):x+' '+u;b.style.color=typeof x==='boolean'?(x?'#86efac':'#cbd5e1'):'';}$('uartStatus').textContent=(s.uartOK?(s.flags&1?'UART AUTO':'UART STOP'):'UART task ERROR')+' | TX '+s.tx+' | RX FF '+s.ff+' | RX altele '+s.rx;$('lastUART').textContent='41/02 TX: '+s.telemetryTx+' | blocate (CAN lipsa/vechi): '+s.telemetryBlocked+'\n'+(s.lastTelemetry||'--')+'\n7D/0A RPM TX: '+s.rpm7dTx+' | 7D/03 speed TX: '+s.speed7dTx+'\nUltimul cadru: '+(s.last||'--');}catch(e){for(let [k] of fields)$('val_'+k).textContent='--';$('uartStatus').textContent='Conexiune indisponibila';}setTimeout(livePoll,500)}livePoll();

</script></body></html>)GPSWEB";

void setup(){
  Serial.begin(115200); bootId=esp_random(); lockFrames=xSemaphoreCreateMutex();
  if(!lockFrames){Serial.println("Mutex error");return;}
  twai_general_config_t g=TWAI_GENERAL_CONFIG_DEFAULT(GPIO_NUM_15,GPIO_NUM_16,TWAI_MODE_LISTEN_ONLY);
  g.tx_queue_len=0; g.rx_queue_len=256;
  twai_timing_config_t t=TWAI_TIMING_CONFIG_500KBITS(); twai_filter_config_t f=TWAI_FILTER_CONFIG_ACCEPT_ALL();
  esp_err_t e=twai_driver_install(&g,&t,&f);
  if(e==ESP_OK){e=twai_start();if(e==ESP_OK){canOK=true;if(xTaskCreate(canTask,"can_rx",4096,nullptr,3,nullptr)!=pdPASS){canOK=false;e=ESP_ERR_NO_MEM;twai_stop();twai_driver_uninstall();}}else twai_driver_uninstall();}
  canError=(int)e;
  loadConfig();hu.begin(38400,SERIAL_8N1,2,1);
  uartTaskOK=xTaskCreate(bridgeTask,"raise_tx",6144,nullptr,2,nullptr)==pdPASS;
  WiFi.mode(WIFI_AP); WiFi.softAP("Smart451-CANBOX","smart451can");
  server.on("/",HTTP_GET,[]{server.sendHeader("Cache-Control","no-store");server.send_P(200,"text/html; charset=utf-8",PAGE);});
  server.on("/snapshot",HTTP_GET,sendSnapshot);
  server.on("/live",HTTP_GET,sendLive);server.on("/config",HTTP_POST,handleConfig);server.on("/uartstop",HTTP_POST,handleStop);server.on("/center",HTTP_POST,handleCenter);server.on("/tripreset",HTTP_POST,handleTripReset);server.begin();
  Serial.println(WiFi.softAPIP());
}
void loop(){server.handleClient();delay(1);}
