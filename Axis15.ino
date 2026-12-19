// ПК 15 | Валентина, Максим С. | SimulIDE 1.1.0 | Arduino Uno
// UART 9600 8N1, конец строки CR или LF. Пример: HOME, MOVETO 40, MOVE -5, POS?
// При HOME замкнуть MIN, разомкнуть при отходе, замкнуть при медленном
// подходе, после OK HOME разомкнуть. В модели выключатели ручные.
// Учебная симуляция. Защитные цепи реального станка здесь не моделируются.
#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>

enum Mode { NOT_HOMED, HOMING, IDLE, MOVING, JOG, ALARM, ESTOP };
enum Stage { SEEK, BACKOFF, RELEASE, FINE };
const char *const names[]={"NOT_HOMED","HOMING","IDLE","MOVING","JOG","ALARM","ESTOP"};
const char *const stages[]={"SEEK MIN","BACK 2mm","OPEN MIN","SLOW MIN"};
const byte EM=2, MIN_SW=3, MAX_SW=4, CLK=5, DT=6, KEY=7, LED=8, SOUND=9;
const int STEPS_MM=20;
const long LAST=200L*STEPS_MM;
const int jogSteps[]={STEPS_MM/10,STEPS_MM,10*STEPS_MM};
const char *const jogText[]={"0.1","1","10"};
Mode mode=NOT_HOMED;
Stage stage=SEEK;
bool homed=false;
volatile bool emergency=false;
long pos=0, target=0, origin=0, queuePos[8];
byte head=0, count=0, jogIndex=0, phase=2;
float speedSet=10, accelSet=25, vmax=0, accel=0, rate=0;
uint32_t lastStep=0, period=0, releaseTime=0;
int8_t direction=1;

bool active(byte pin){return digitalRead(pin)==LOW;}
bool fault(){return mode==ESTOP || mode==ALARM;}
bool moving(){return mode==MOVING || mode==JOG;}
void emergencyISR(){
  emergency=true;
  PORTC &= 0xF0;  // A0..A3 выключаются в самом прерывании
}
void coils(){
  // A3, A2, A1, A0 -> A+, B+, A-, B-. Одна фаза на полный шаг.
  noInterrupts();
  if(!emergency) PORTC=(PORTC&0xF0)|(8>>phase);
  interrupts();
}
void haltAxis(bool invalidate){
  head=count=0;
  rate=0;
  target=pos;
  if(invalidate || mode==HOMING) homed=false;
  mode=homed ? IDLE : NOT_HOMED;
}
void trip(bool estop){
  haltAxis(true);
  mode=estop ? ESTOP : ALARM;
  PORTC &= 0xF0;
  digitalWrite(LED,HIGH);
  tone(SOUND,estop?1400:850);
  Serial.println(estop?F("ESTOP"):F("ALARM"));
}
void checkInputs(){
  if(emergency || active(EM)){
    if(mode!=ESTOP) trip(true);
    return;
  }
  if((moving() && (active(MIN_SW)||active(MAX_SW))) ||
     (mode==HOMING && active(MAX_SW))) trip(false);
}
void stepOnce(){
  phase=(phase+direction+4)&3;
  coils();
  pos+=direction;
}
// Скорости на границах шага. До точки торможения v²=2as,
// после неё v²=2a*Sост. Если vmax не достигнута, профиль треугольный.
float boundary(long distance){
  float square=2.0f*accel*distance;
  return square>=vmax*vmax?vmax:sqrtf(square);
}
void planStep(){
  long done=labs(pos-origin), left=labs(target-pos);
  float v0=boundary(min(done,left));
  float v1=boundary(min(done+1,left-1));
  rate=(v0+v1)*0.5f;
  if(rate==0) rate=min(vmax,sqrtf(accel)*0.5f); // один шаг
  period=(uint32_t)(1000000.0f/rate+0.5f);
}
void beginMove(long dest,bool manual){
  origin=pos;
  target=dest;
  direction=dest>pos?1:-1;
  vmax=speedSet*STEPS_MM;
  accel=accelSet*STEPS_MM;
  mode=manual?JOG:MOVING;
  lastStep=micros();
  planStep();
  checkInputs();
}
void enqueue(long dest,bool manual){
  if(dest<0 || dest>LAST){Serial.println(F("ERR LIMIT"));return;}
  if(count==8){Serial.println(F("ERR QUEUE FULL"));return;}
  if(!moving()){
    if(dest!=pos) beginMove(dest,manual);
  }else{
    queuePos[(head+count)&7]=dest;
    count++;
  }
  if(!manual && !fault()) Serial.println(F("OK"));
}
long planned(){return count?queuePos[(head+count-1)&7]:(moving()?target:pos);}
void finishMove(){
  bool manual=(mode==JOG);
  rate=0;
  while(count){
    long next=queuePos[head];
    head=(head+1)&7;
    count--;
    if(next!=pos){beginMove(next,manual);return;}
  }
  mode=homed?IDLE:NOT_HOMED;
  if(!manual) Serial.println(F("DONE"));
}
void homeLeg(byte part){
  stage=(Stage)part;
  origin=pos;
  direction=stage==BACKOFF?1:-1;
  rate=STEPS_MM*(stage==SEEK?5.0f:stage==FINE?0.5f:1.0f);
  period=(uint32_t)(1000000.0f/rate);
  lastStep=micros();
  Serial.print(F("HOME "));Serial.println(stages[stage]);
}
void homeTick(){
  bool hit=active(MIN_SW);
  if(stage==SEEK && hit){homeLeg(BACKOFF);return;}
  if(stage==BACKOFF && pos-origin>=2*STEPS_MM){
    rate=0; stage=RELEASE;releaseTime=millis();
    if(hit) Serial.println(F("HOME OPEN MIN"));
  }
  if(stage==RELEASE){
    if(!hit) homeLeg(FINE);
    else if(millis()-releaseTime>=15000UL) trip(false);
    return;
  }
  if(stage==FINE && hit){
    homed=true;pos=target=0;rate=0;mode=IDLE;
    Serial.println(F("OK HOME 0.00"));return;
  }
  if(labs(pos-origin)>=(stage==SEEK?LAST+10L*STEPS_MM:6L*STEPS_MM)){
    trip(false);return;
  }
  uint32_t now=micros();
  if(now-lastStep>=period){lastStep=now;stepOnce();}
}
void motion(){
  checkInputs();
  if(mode==HOMING){homeTick();return;}
  if(!moving()) return;
  uint32_t now=micros();
  if(now-lastStep<period) return;
  lastStep=now;
  stepOnce();
  if(pos==target) finishMove();
  else planStep();
}
void resetAxis(){
  if(active(EM)){Serial.println(F("ERR ESTOP"));return;}
  if(active(MIN_SW)||active(MAX_SW)){Serial.println(F("ERR LIMIT"));return;}
  noInterrupts();
  emergency=active(EM);
  interrupts();
  if(emergency) return;
  haltAxis(false);
  noTone(SOUND);digitalWrite(LED,LOW);coils();
  Serial.println(F("OK RESET"));
}
void command(char *line){
  char *cmd=strtok(line," \t");
  if(!cmd) return;
  char *arg=strtok(NULL," \t");
  if(!strcmp(cmd,"STOP")){
    if(!fault()) haltAxis(false);
    Serial.println(F("OK STOP"));return;
  }
  if(strtok(NULL," \t")){Serial.println(F("ERR ARG"));return;}
  if(!strcmp(cmd,"POS?") && !arg){
    Serial.print(F("POS "));Serial.print(pos/(float)STEPS_MM,2);
    Serial.print(' ');Serial.print(names[mode]);
    Serial.print(F(" V="));Serial.print(rate/STEPS_MM,2);
    Serial.print(F(" Q="));Serial.println(count);return;
  }
  if(!strcmp(cmd,"RESET") && !arg){resetAxis();return;}
  if(fault()){Serial.println(mode==ALARM?F("ERR ALARM"):F("ERR ESTOP"));return;}
  if(!strcmp(cmd,"HOME") && !arg){
    if(moving() || mode==HOMING){Serial.println(F("ERR BUSY"));return;}
    homed=false;mode=HOMING;homeLeg(SEEK);checkInputs();return;
  }
  bool absolute=!strcmp(cmd,"MOVETO"),relative=!strcmp(cmd,"MOVE");
  bool speed=!strcmp(cmd,"SPEED"),acc=!strcmp(cmd,"ACCEL");
  if(!(absolute||relative||speed||acc)){Serial.println(F("ERR CMD"));return;}
  if(absolute&&!homed){Serial.println(F("ERR NOT HOMED"));return;}
  if(!arg){Serial.println(F("ERR ARG"));return;}
  char *end;
  float v=strtod(arg,&end);
  if(*end || end==arg || !isfinite(v)){Serial.println(F("ERR ARG"));return;}
  if(speed||acc){
    if(v<0.1f || v>(speed?40.0f:500.0f)){Serial.println(F("ERR RANGE"));return;}
    if(speed) speedSet=v;else accelSet=v;
    Serial.println(F("OK"));return;
  }
  if(mode==HOMING || mode==JOG){Serial.println(F("ERR BUSY"));return;}
  float dest=(absolute?0:planned())+v*STEPS_MM;
  if(dest<0 || dest>LAST){Serial.println(F("ERR LIMIT"));return;}
  enqueue(lroundf(dest),false);
}
void uartTick(){
  static char buf[48];
  static byte len=0;
  static bool overflow=false;
  if(!Serial.available())return;
  int ch=Serial.read();
  if(ch=='\r'||ch=='\n'){
    buf[len]=0;
    if(overflow) Serial.println(F("ERR LINE"));else if(len) command(buf);
    len=0;overflow=false;
  }else if(len<sizeof(buf)-1) buf[len++]=toupper(ch);
  else overflow=true;
}
void encoder(){
  static bool raw=false,stable=false;
  static uint32_t changed=0;
  static byte prev=0;
  static int8_t ticks=0;
  static const int8_t quad[]={0,-1,1,0,1,0,0,-1,-1,0,0,1,0,1,-1,0};
  bool down=active(KEY);
  if(down!=raw){raw=down;changed=millis();}
  if(stable!=raw && millis()-changed>=20){
    stable=raw;
    if(stable) jogIndex=(jogIndex+1)%3;
  }
  byte ab=(digitalRead(CLK)<<1)|digitalRead(DT);
  if((prev^ab)==3)ticks=0;
  else ticks+=quad[(prev<<2)|ab];
  prev=ab;
  if(mode!=IDLE && mode!=JOG && mode!=NOT_HOMED){ticks=0;return;}
  if(abs(ticks)>=4){
    enqueue(planned()+(ticks>0?1:-1)*jogSteps[jogIndex],true);
    ticks=0;
  }
}
// AIP31068: отдельная передача для каждой команды или буквы.
// За один проход loop передаётся максимум один байт с управляющим кодом.
void lcdSend(byte ctrl,byte data){
  Wire.beginTransmission(0x3E);
  Wire.write(ctrl);Wire.write(data);Wire.endTransmission();
}
void screen(){
  static const byte initCmd[]={0x38,0x0C,0x01,0x06};
  static const byte addr[]={0,64,20,84};
  static byte init=0,row=0,col=0;
  static char line[21];
  static uint32_t stamp=0;
  uint32_t now=millis();
  if(init<4){
    if(now-stamp<(init?3UL:50UL))return;
    lcdSend(0,initCmd[init++]);stamp=now;return;
  }
  if(now==stamp)return;
  if(moving() && (uint32_t)(micros()-lastStep)+650UL>=period)return;
  stamp=now;
  if(!col){
    char num[14];
    if(row==0){
      dtostrf(pos/(float)STEPS_MM,7,2,num);
      snprintf(line,21,"X %s mm",num);
    }else if(row==1) snprintf(line,21,"%s",names[mode]);
    else if(row==2){
      dtostrf(rate/STEPS_MM,6,2,num);
      snprintf(line,21,"V %s mm/s",num);
    }else if(mode==HOMING) snprintf(line,21,"%s",stages[stage]);
    else snprintf(line,21,"JOG %s mm  Q %u/8",jogText[jogIndex],(unsigned)count);
    for(byte i=strlen(line);i<20;i++)line[i]=' ';
    lcdSend(0,0x80|addr[row]);
  }else lcdSend(0x40,line[col-1]);
  if(++col==21){col=0;row=(row+1)&3;}
}
void setup(){
  Serial.begin(9600);
  for(byte p=EM;p<=KEY;p++) pinMode(p,INPUT_PULLUP);
  pinMode(LED,OUTPUT);pinMode(SOUND,OUTPUT);
  DDRC|=0x0F;
  attachInterrupt(digitalPinToInterrupt(EM),emergencyISR,FALLING);
  checkInputs();
  if(!fault())coils();
  Wire.begin();
  #if defined(WIRE_HAS_TIMEOUT)
    Wire.setWireTimeout(2500,true);
  #endif
  Serial.println(F("READY 9600"));
}
void loop(){
  motion();uartTick();motion();encoder();motion();screen();
}
