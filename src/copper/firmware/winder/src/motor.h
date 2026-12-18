#pragma once
#include <Arduino.h>
#include "soc/gpio_struct.h"
struct MotorState {
  int32_t ticks;
  uint32_t invalid;
  int a,b,mode;
  uint32_t epoch;
  const char* note;
};
namespace spool {
constexpr int rightPin=33,leftPin=32;
portMUX_TYPE encLock=portMUX_INITIALIZER_UNLOCKED;
SemaphoreHandle_t lock;
uint8_t previousAB;
volatile int32_t ticks;
volatile uint32_t invalid;
DRAM_ATTR static const int8_t delta[]={0,-1,1,0,1,0,0,-1,-1,0,0,1,0,1,-1,0};
bool ready;
int mode=0,sign=0;
uint32_t epoch,started,beat,progressAt,lastStop,errorsAtStart;
int32_t origin,lastProgress,target;
const char* note="";
void IRAM_ATTR edge(){
  portENTER_CRITICAL_ISR(&encLock);
  uint32_t pins=GPIO.in;
  uint8_t ab=(((pins>>18)&1)<<1)|((pins>>19)&1);
  int d=delta[previousAB*4+ab];
  if(d) ticks=ticks+d;
  else if(previousAB!=ab) invalid=invalid+1;
  previousAB=ab;
  portEXIT_CRITICAL_ISR(&encLock);
}
void halt(const char* reason){
  if(ready){ledcWrite(rightPin,0);ledcWrite(leftPin,0);}
  if(mode) lastStop=millis();
  mode=0;
  epoch++;
  note=reason;
}
void monitor(void*){
  while(true){
    xSemaphoreTake(lock,portMAX_DELAY);
    if(mode){
      uint32_t now=millis();
      int32_t pos=ticks;
      if(mode==1 && now-beat>=650) halt("Связь с панелью потеряна");
      else if(invalid!=errorsAtStart) halt("Ошибка энкодера");
      else if(sign*(int64_t(pos)-origin)<-3) halt("Обратный ход энкодера");
      else if(mode==2 && sign*(int64_t(target)-pos)<=0) halt("Цель достигнута");
      else if(now-started>=120000) halt("Лимит времени движения");
      else if(sign*(int64_t(pos)-lastProgress)>0){lastProgress=pos;progressAt=now;}
      else if(now-progressAt>=800) halt("Нет движения энкодера");
    }
    xSemaphoreGive(lock);
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}
}
static void motorInit(){
  using namespace spool;
  pinMode(rightPin,OUTPUT);digitalWrite(rightPin,LOW);
  pinMode(leftPin,OUTPUT);digitalWrite(leftPin,LOW);
  pinMode(18,INPUT_PULLUP);pinMode(19,INPUT_PULLUP);
  previousAB=(digitalRead(18)<<1)|digitalRead(19);
  attachInterrupt(18,edge,CHANGE);attachInterrupt(19,edge,CHANGE);
  lock=xSemaphoreCreateMutex();
  epoch=esp_random();
  ready=ledcAttach(rightPin,20000,8) && ledcAttach(leftPin,20000,8);
  if(!ready) note="Ошибка ШИМ";
  if(xTaskCreate(monitor,"motor",3072,nullptr,3,nullptr)!=pdPASS){ready=false;note="Ошибка контроля";}
}
static MotorState motorSnapshot(){
  using namespace spool;
  xSemaphoreTake(lock,portMAX_DELAY);
  MotorState s={ticks,invalid,digitalRead(18),digitalRead(19),mode,epoch,note};
  xSemaphoreGive(lock);
  return s;
}
static void motorStop(){
  using namespace spool;
  xSemaphoreTake(lock,portMAX_DELAY);halt("Остановлено");xSemaphoreGive(lock);
}
static bool motorZero(){
  using namespace spool;
  xSemaphoreTake(lock,portMAX_DELAY);
  bool ok=!mode;
  if(ok){portENTER_CRITICAL(&encLock);ticks=0;portEXIT_CRITICAL(&encLock);epoch++;note="Счётчик обнулён";}
  xSemaphoreGive(lock);
  return ok;
}
static bool motorPulse(uint32_t token){
  using namespace spool;
  xSemaphoreTake(lock,portMAX_DELAY);
  bool ok=mode && epoch==token && millis()-beat<650;
  if(ok) beat=millis();
  xSemaphoreGive(lock);
  return ok;
}
static bool motorStart(int dir,bool automatic,int32_t goal,int percent,uint32_t token){
  using namespace spool;
  xSemaphoreTake(lock,portMAX_DELAY);
  bool ok=ready && !mode && epoch==token && millis()-lastStop>=100;
  if(ok){
    sign=dir;target=goal;origin=lastProgress=ticks;errorsAtStart=invalid;
    started=beat=progressAt=millis();mode=automatic?2:1;
    note="";ledcWrite(dir>0?leftPin:rightPin,0);ledcWrite(dir>0?rightPin:leftPin,(percent*255+50)/100);
  }
  xSemaphoreGive(lock);
  return ok;
}
