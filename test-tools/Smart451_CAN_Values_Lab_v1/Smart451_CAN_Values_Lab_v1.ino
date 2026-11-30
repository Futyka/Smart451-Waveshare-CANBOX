/* Smart451 CAN Values Lab v1 - Waveshare ESP32-S3
 * CAN TX GPIO15 / RX GPIO16, 500 kbit/s. Default strictly listen-only.
 * No UART to head unit. No writes/coding to ECU. Optional single read-only
 * diagnostic request, explicitly enabled, stationary only; returns to listen-only.
 * Sources: Smart-Forum CAN Dump, Smart Zusatzdisplay page 5, Fuel cut-off thread,
 * and previous Smart451 CAN logger tests. Candidate signals are NOT calibrated.
 */
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <driver/twai.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

WebServer server(80);
constexpr uint32_t SAMPLE_MS=200, FRESH_MS=1000, OBD_TIMEOUT_MS=1200;
constexpr uint16_t ids[]={0x608,0x308,0x210,0x212,0x23A,0x418,0x0C2,0x412,0x408};
constexpr size_t N=sizeof(ids)/sizeof(ids[0]);
struct Frame {uint32_t ms; uint8_t dlc, data[8]; bool seen;};
Frame latest[N];
struct Sample {uint32_t ms; Frame f[N]; char event[32]; uint8_t q[2], response[8], responseLen; uint16_t responseId; uint32_t responseMs;};
Sample *logbuf=nullptr; size_t capacity=0, used=0, head=0;
uint32_t lastSample=0, lost=0, total=0, rxMissed=0, diagStart=0;
bool recording=false, canOK=false, normal=false, diagPending=false, diagAllowed=false;
uint8_t reqMode=0, reqPid=0; Frame response; uint16_t responseId=0;
String diagText="Nicio interogare", canError="";
float fuelFactor=.003120192f;
// Explicit prototypes keep Arduino's .ino preprocessor from placing them before Frame.
String bytes(const Frame& f);
bool valid(const Frame& f,uint8_t n,uint32_t now);
uint16_t be(const Frame& f,int i);
uint16_t le(const Frame& f,int i);
String gear(const Frame& f,uint32_t now);
String fields(const Frame* f,uint32_t now);
String value(bool ok,float x,int dec=2);
void capture(const char* event="");


String hx(uint8_t x){char b[3];snprintf(b,sizeof(b),"%02X",x);return String(b);}
String idhex(uint16_t x){char b[5];snprintf(b,sizeof(b),"%03X",x);return String(b);}
String bytes(const Frame& f){if(!f.seen)return "";String s;for(uint8_t i=0;i<f.dlc;i++){if(i)s+=' ';s+=hx(f.data[i]);}return s;}
bool valid(const Frame& f,uint8_t n,uint32_t now){return f.seen&&f.dlc>=n&&uint32_t(now-f.ms)<=FRESH_MS;}
uint16_t be(const Frame& f,int i){return (uint16_t(f.data[i])<<8)|f.data[i+1];}
uint16_t le(const Frame& f,int i){return uint16_t(f.data[i])|(uint16_t(f.data[i+1])<<8);}
int32_t signmag(uint16_t w){return (w&0x8000)?-int32_t(w&0x7fff):int32_t(w);}
int32_t signed16(uint16_t w){return (w&0x8000)?int32_t(w)-65536:int32_t(w);}
String value(bool ok,float x,int dec){return ok?String(x,dec):String("");}
String integer(bool ok,int32_t x){return ok?String(x):String("");}
String gear(const Frame& f,uint32_t now){if(!valid(f,1,now))return "";uint8_t x=f.data[0];if(x==0x4e)return "N";if(x==0x52)return "R";if(x>=1&&x<=5)return "A"+String(x);if(x>=0x31&&x<=0x35)return "M"+String(x-0x30);return "0x"+hx(x);}
// Same derived columns for web and CSV. No invented speed calibration.
String fields(const Frame* f,uint32_t now){
  bool a=valid(f[0],7,now),o=valid(f[1],7,now),p=valid(f[2],3,now),r=valid(f[3],4,now),s=valid(f[4],2,now),st=valid(f[6],2,now),k=valid(f[7],6,now),fu=valid(f[8],1,now);
  uint16_t raw=be(f[0],5), sw=le(f[6],0);
  float speed=be(f[4],0)*.036f; // hypothesis: big-endian cm/s, not validated
  float rate=raw*fuelFactor;
  String out=integer(a,raw)+","+value(a,rate,4)+","+value(a,raw*.0144f,4)+","+value(a&&s&&speed>=1, speed>=1?rate*100/speed:0,3);
  out+=","+integer(valid(f[0],1,now),int(f[0].data[0])-40)+","+integer(valid(f[0],2,now),int(f[0].data[1])-40);
  out+=","+integer(o,int(f[1].data[5])-40)+","+integer(o,int(f[1].data[6])-40);
  out+=","+integer(p,f[2].data[2])+","+value(p,f[2].data[2]*.4f,1)+","+integer(r,be(f[3],2));
  out+=","+integer(s,be(f[4],0))+","+integer(s,le(f[4],0))+","+value(s,speed,3)+","+gear(f[5],now);
  out+=","+integer(st,sw)+","+value(st,signmag(sw)*.04375f,3)+","+value(st,signed16(sw)*.04375f,3);
  out+=","+integer(k,(uint32_t(f[7].data[3])<<16)|(uint32_t(f[7].data[4])<<8)|f[7].data[5]);
  out+=","+value(fu,f[8].data[0]*.5f,1);
  return out;
}
void capture(const char* event){
  if(!logbuf||!capacity)return;
  Sample &x=logbuf[head];x.ms=millis();memcpy(x.f,latest,sizeof(latest));snprintf(x.event,sizeof(x.event),"%s",event);
  x.q[0]=reqMode;x.q[1]=reqPid;x.responseLen=response.seen?response.dlc:0;x.responseId=responseId;x.responseMs=response.ms;memcpy(x.response,response.data,8);
  head=(head+1)%capacity;if(used<capacity)used++;else lost++;
}
bool startCAN(bool active){
  if(canOK){twai_status_info_t status; if(twai_get_status_info(&status)==ESP_OK)rxMissed+=status.rx_missed_count; if(twai_stop()!=ESP_OK||twai_driver_uninstall()!=ESP_OK){canOK=false;canError="CAN stop/uninstall failed; reboot";return false;}canOK=false;}
  normal=active;
  twai_general_config_t g=TWAI_GENERAL_CONFIG_DEFAULT(GPIO_NUM_15,GPIO_NUM_16,active?TWAI_MODE_NORMAL:TWAI_MODE_LISTEN_ONLY);
  g.tx_queue_len=active?4:0;g.rx_queue_len=256;
  twai_timing_config_t t=TWAI_TIMING_CONFIG_500KBITS();twai_filter_config_t f=TWAI_FILTER_CONFIG_ACCEPT_ALL();
  esp_err_t e=twai_driver_install(&g,&t,&f);if(e!=ESP_OK){canError="CAN install: "+String((int)e);return false;}
  e=twai_start();if(e!=ESP_OK){twai_driver_uninstall();canError="CAN start: "+String((int)e);return false;}
  canOK=true;canError="";return true;
}
void finishDiag(const char* reason){diagPending=false;capture(reason);if(!startCAN(false))diagText+=" | ERROR: listen-only restart failed";}
void readCAN(){if(!canOK)return;twai_message_t m;for(int i=0;i<256&&twai_receive(&m,0)==ESP_OK;i++){
  total++;if(m.extd||m.rtr||m.data_length_code>8)continue;
  for(size_t k=0;k<N;k++)if(m.identifier==ids[k]){Frame& f=latest[k];f.ms=millis();f.dlc=m.data_length_code;memset(f.data,0,8);memcpy(f.data,m.data,f.dlc);f.seen=true;break;}
  if(diagPending&&m.identifier==0x7e8&&m.data_length_code>=3){
    uint8_t n=m.data[0]&15;bool sf=(m.data[0]>>4)==0&&n>=2&&n<=m.data_length_code-1;
    bool positive=sf&&m.data[1]==reqMode+0x40&&m.data[2]==reqPid;
    bool negative=sf&&n>=3&&m.data[1]==0x7f&&m.data[2]==reqMode;
    bool first=(m.data[0]>>4)==1&&m.data_length_code>=4&&m.data[2]==reqMode+0x40&&m.data[3]==reqPid;
    if(!positive&&!negative&&!first)continue;
    response.ms=millis();response.seen=true;response.dlc=m.data_length_code;memset(response.data,0,8);memcpy(response.data,m.data,response.dlc);responseId=m.identifier;
    diagText="RX "+idhex(responseId)+" "+bytes(response);
    if(positive&&reqMode==1&&reqPid==0x5e&&n>=4)diagText+=" | "+String(((uint16_t(m.data[3])<<8)|m.data[4])*.05f,3)+" L/h";
    if(positive&&reqMode==1&&reqPid==0x0d&&n>=3)diagText+=" | "+String(m.data[3])+" km/h";
    if(positive&&reqMode==0x21)diagText+=" | RAW only: scaling unknown";
    if(first)diagText+=" | multi-frame: first frame only; no flow control";
    if(negative)diagText+=" | negative response";
    // Response pending (NRC 78): wait within original timeout, no repeat request.
    if(negative&&m.data[3]==0x78){capture("OBD_PENDING");continue;}
    finishDiag("OBD_RX");break;
  }
}}
void ok(){server.send(200,"text/plain","OK");}
void bad(const char* s){server.send(400,"text/plain",s);}
void queryOBD(){
  if(!diagAllowed||diagPending||normal||!canOK){bad("Activeaza temporar OBD (stationar), asteapta finalizarea");return;}
  String q=server.arg("q");if(q=="015E"){reqMode=1;reqPid=0x5e;}else if(q=="2128"){reqMode=0x21;reqPid=0x28;}else if(q=="010D"){reqMode=1;reqPid=0x0d;}else{bad("PID invalid");return;}
  // One-time authorization per request. No automatic diagnostic polling.
  diagAllowed=false;response=Frame();responseId=0;diagText="TX 7E0 02 "+hx(reqMode)+" "+hx(reqPid);
  if(!startCAN(true)){startCAN(false);bad("CAN normal failed");return;}
  twai_message_t m={};m.identifier=0x7e0;m.data_length_code=8;m.data[0]=2;m.data[1]=reqMode;m.data[2]=reqPid;m.ss=1; // single-shot: no automatic retransmission
  diagStart=millis();diagPending=true;capture("OBD_TX");if(twai_transmit(&m,0)!=ESP_OK){diagText="TX failed";finishDiag("OBD_TX_FAIL");bad("TX failed");return;}ok();
}
const char* columns="fuel_raw_be,fuel_Lh_candidate,fuel_Lh_if_1uL_250ms,fuel_L100km_candidate,coolant_C,intake_C,oil_D5_C_candidate,oil_D6_C_candidate,pedal_raw,pedal_pct,rpm,speed_raw_BE,speed_raw_LE,speed_kmh_candidate,gear,steer_raw_LE,steer_signmag_deg_candidate,steer_int16_deg_candidate,odo_BE_candidate,fuel_L_candidate";
void status(){
  uint32_t now=millis();twai_status_info_t st={};uint32_t missed=rxMissed;if(canOK&&twai_get_status_info(&st)==ESP_OK)missed+=st.rx_missed_count;
  String out="{\"can\":"+String(canOK?1:0)+",\"normal\":"+String(normal?1:0)+",\"pending\":"+String(diagPending?1:0)+",\"armed\":"+String(diagAllowed?1:0)+",\"rec\":"+String(recording?1:0)+",\"count\":"+String(used)+",\"capacity\":"+String(capacity)+",\"lost\":"+String(lost)+",\"rxMissed\":"+String(missed)+",\"total\":"+String(total)+",\"factor\":"+String(fuelFactor,9)+",\"error\":\""+canError+"\",\"diag\":\""+diagText+"\",\"values\":\""+fields(latest,now)+"\",\"frames\":[";
  for(size_t i=0;i<N;i++){if(i)out+=",";out+="{\"id\":\""+idhex(ids[i])+"\",\"data\":\""+bytes(latest[i])+"\",\"age\":"+String(latest[i].seen?int32_t(now-latest[i].ms):-1)+"}";}out+="]}";server.send(200,"application/json",out);
}
void csv(){
  if(diagPending){bad("Asteapta raspuns OBD");return;}recording=false;
  server.sendHeader("Content-Disposition","attachment; filename=Smart451_CAN_Values_Lab_v1.csv");server.setContentLength(CONTENT_LENGTH_UNKNOWN);server.send(200,"text/csv","");
  String h="ms,event,fuel_factor,";h+=columns;for(size_t k=0;k<N;k++)h+=",can_"+idhex(ids[k])+",age_"+idhex(ids[k])+"_ms";h+=",obd_request,obd_response_id,obd_response_hex,obd_response_age_ms\r\n";
  // Export factor remains constant within a recording; factor changes are locked while buffer is nonempty.
  server.sendContent(h);String chunk;chunk.reserve(3000);
  if(logbuf){size_t start=(head+capacity-used)%capacity;for(size_t i=0;i<used;i++){const Sample &x=logbuf[(start+i)%capacity];
    chunk+=String(x.ms)+","+x.event+","+String(fuelFactor,9)+","+fields(x.f,x.ms);
    for(size_t k=0;k<N;k++){chunk+=","+bytes(x.f[k])+","+(x.f[k].seen?String(uint32_t(x.ms-x.f[k].ms)):String(""));}
    chunk+=","+(x.q[0]?hx(x.q[0])+hx(x.q[1]):String(""))+","+(x.responseLen?idhex(x.responseId):String(""))+",";
    for(uint8_t j=0;j<x.responseLen;j++){if(j)chunk+=' ';chunk+=hx(x.response[j]);}
    chunk+=",";if(x.responseLen)chunk+=String(uint32_t(x.ms-x.responseMs));chunk+="\r\n";
    if(chunk.length()>2048){server.sendContent(chunk);chunk="";readCAN();}}
  }if(chunk.length())server.sendContent(chunk);server.sendContent("");
}
const char PAGE[] PROGMEM=R"WEB(<!doctype html><html lang="ro"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Smart451 CAN Values Lab</title><style>
body{background:#101827;color:#e6edf5;font:16px Arial;max-width:1000px;margin:12px auto;padding:0 10px}section{background:#233044;padding:14px;border-radius:12px;margin:10px 0}h2,h3{margin:8px 0}button,input{font:inherit;padding:9px;margin:4px;border-radius:6px}button{background:#2563eb;color:white;border:0}.red{background:#b91c1c}.green{background:#15803d}small{color:#b9c6d9}.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(145px,1fr));gap:8px}.card{background:#111b2b;padding:10px;border-radius:8px}.card b{display:block;font-size:22px;margin-top:5px}.cand{color:#facc15}pre{white-space:pre-wrap;overflow-wrap:anywhere}table{border-collapse:collapse;width:100%;font:14px monospace}td,th{padding:6px;text-align:left;border-bottom:1px solid #43516a}#status{font-weight:bold}.stale{opacity:.55}</style>
<h2>Smart 451 CDI • CAN Values Lab v1</h2><p id="status">Conectare...</p><small>500 kbit/s • Implicit listen-only • Galben = candidat nevalidat • Fara UART multimedia</small>
<section><h3>Consum si motor</h3><div class="grid" id="cards"></div><p><label>Factor consum candidat <input id="factor" type="number" step="0.000000001" min="0.000001" max="1" value="0.003120192"></label><button onclick="act('/factor?v='+encodeURIComponent($('factor').value))">Aplica</button></p><small>Factor modificabil doar cu jurnal gol. L/100 km este estimat din viteza CAN ipotetica; sub 1 km/h nu se afiseaza. Nu fortam consumul la zero la eliberarea pedalei.</small></section>
<section><h3>Cadre CAN brute</h3><table><thead><tr><th>ID</th><th>Payload</th><th>Varsta ms</th></tr></thead><tbody id="frames"></tbody></table></section>
<section><h3>OBD de referinta (optional, stationar)</h3><small>Activeaza pentru o singura solicitare fizica 7E0. Temporar CAN normal, apoi revine la listen-only. Nu se trimit solicitari periodice. 2128: raspuns brut, fara formula inventata. Raspuns ISO-TP multiframe: doar primul cadru.</small><p><button onclick="if(confirm('Masina este stationara? Autorizezi o singura citire OBD?'))act('/arm')">Autorizeaza o citire</button><button onclick="act('/disarm')">Dezactiveaza</button></p><button onclick="act('/obd?q=015E')">015E - Fuel rate</button><button onclick="act('/obd?q=2128')">2128 - RAW</button><button onclick="act('/obd?q=010D')">010D - Speed</button><pre id="diag"></pre></section>
<section><h3>Jurnal CSV (5 esantioane/secunda)</h3><button class="green" onclick="act('/record')">START LOG</button><button class="red" onclick="act('/stop')">STOP LOG</button><button onclick="location.href='/csv'">EXPORT CSV</button><button onclick="if(confirm('Stergi toate datele?'))act('/clear')">Sterge</button><p id="log"></p><small>Marcheaza conditiile de test. Pasagerul poate opera interfata in mers, nu soferul. Exportul opreste jurnalul. Ring buffer: datele vechi se suprascriu la umplere.</small><div id="marks"></div></section>
<script>const $=x=>document.getElementById(x);let init=false;const labels=[['Fuel RAW',''],['Consum candidat',' L/h'],['Consum daca 1µL/250ms',' L/h'],['Consum estimat',' L/100km'],['Coolant',' °C'],['Intake',' °C'],['Ulei D5 candidat',' °C'],['Ulei D6 candidat',' °C'],['Pedala RAW',''],['Pedala',' %'],['RPM',' rpm'],['Viteza RAW BE',''],['Viteza RAW LE',''],['Viteza candidat',' km/h'],['Treapta',''],['Directie RAW LE',''],['Directie sign-magnitude',' °'],['Directie int16',' °'],['Kilometraj candidat',' km'],['Combustibil 0.5 L/count',' L']];const candidates=new Set([1,2,3,6,7,13,16,17,18,19]);labels.forEach((x,i)=>{let d=document.createElement('div');d.className='card'+(candidates.has(i)?' cand':'');d.textContent=x[0];let b=document.createElement('b');b.id='v'+i;b.textContent='--';d.append(b);$('cards').append(d)});async function act(url){try{const r=await fetch(url,{cache:'no-store',method:'POST'});if(!r.ok)alert(await r.text())}catch(e){alert('Conexiune pierduta')}}for(let [name,key] of [['Contact','IGNITION'],['Motor rece','COLD'],['Ralanti','IDLE'],['Motor cald','WARM'],['AC ON','AC_ON'],['AC OFF','AC_OFF'],['Accelereaza','ACCEL'],['Viteza constanta','STEADY'],['Frana motor','OVERRUN'],['Motor oprit','ENGINE_OFF'],['Volan centru','CENTER'],['Volan stanga 90','LEFT_90'],['Volan dreapta 90','RIGHT_90']]){let b=document.createElement('button');b.textContent=name;b.onclick=()=>act('/mark?m='+key);$('marks').append(b)}async function poll(){try{let r=await fetch('/status',{cache:'no-store'}),s=await r.json();if(!init){$('factor').value=s.factor;init=true}$('status').textContent=(s.can?(s.normal?'CAN NORMAL / OBD':'CAN LISTEN-ONLY'):'CAN ERROR')+' | cadre '+s.total+' | RX missed '+s.rxMissed+' '+s.error;let a=s.values.split(',');labels.forEach((x,i)=>$('v'+i).textContent=a[i]?a[i]+x[1]:'--');$('frames').replaceChildren();s.frames.forEach(f=>{let tr=document.createElement('tr');if(f.age<0||f.age>1000)tr.className='stale';for(let t of [f.id,f.data||'--',f.age<0?'--':f.age]){let td=document.createElement('td');td.textContent=t;tr.append(td)}$('frames').append(tr)});$('diag').textContent=(s.pending?'In curs':s.armed?'Autorizat':'Neautorizat')+' | '+s.diag;$('log').textContent=(s.rec?'RECORDING':'STOP')+' | '+s.count+'/'+s.capacity+' | suprascrise '+s.lost}catch(e){$('status').textContent='Conexiune pierduta'}setTimeout(poll,350)}poll();</script></html>)WEB";
void setup(){
 Serial.begin(115200);capacity=8192;logbuf=(Sample*)ps_malloc(capacity*sizeof(Sample));if(!logbuf){capacity=1024;logbuf=(Sample*)malloc(capacity*sizeof(Sample));}if(!logbuf){capacity=256;logbuf=(Sample*)malloc(capacity*sizeof(Sample));}if(!logbuf)capacity=0;
 startCAN(false);WiFi.mode(WIFI_AP);WiFi.softAP("Smart451-CANBOX","smart451can");
 server.on("/",[]{server.send_P(200,"text/html; charset=utf-8",PAGE);});server.on("/status",status);
 server.on("/record",HTTP_POST,[]{if(!capacity){bad("Fara memorie log");return;}recording=true;capture("START");ok();});
 server.on("/stop",HTTP_POST,[]{recording=false;capture("STOP");ok();});
 server.on("/clear",HTTP_POST,[]{if(recording||diagPending){bad("Opreste logul si asteapta OBD");return;}used=head=lost=0;response=Frame();responseId=0;reqMode=reqPid=0;ok();});
 server.on("/mark",HTTP_POST,[]{if(!capacity){bad("Fara memorie log");return;}String m=server.arg("m");if(m.length()==0||m.length()>30){bad("Invalid marker");return;}for(size_t i=0;i<m.length();i++){char c=m[i];if(!((c>='A'&&c<='Z')||(c>='0'&&c<='9')||c=='_')){bad("Invalid marker");return;}}capture(m.c_str());ok();});
 server.on("/factor",HTTP_POST,[]{if(recording||used||diagPending){bad("Opreste logul, exporta si sterge jurnalul inainte");return;}String v=server.arg("v");char* end;float f=strtof(v.c_str(),&end);if(end==v.c_str()||*end||!isfinite(f)||f<.000001f||f>1){bad("Factor invalid");return;}fuelFactor=f;ok();});
 server.on("/arm",HTTP_POST,[]{if(diagPending||!canOK||normal){bad("CAN indisponibil");return;}diagAllowed=true;ok();});
 server.on("/disarm",HTTP_POST,[]{diagAllowed=false;if(diagPending){diagText="Cancelled";finishDiag("OBD_CANCEL");}ok();});
 server.on("/obd",HTTP_POST,queryOBD);server.on("/csv",csv);server.begin();
}
void loop(){readCAN();if(diagPending&&millis()-diagStart>=OBD_TIMEOUT_MS){diagText="Timeout / no matching response";finishDiag("OBD_TIMEOUT");}server.handleClient();uint32_t now=millis();if(recording&&now-lastSample>=SAMPLE_MS){lastSample=now;capture();}delay(1);}
