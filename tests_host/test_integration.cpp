// Runs the actual main.cpp with mocked Arduino/BLE/FreeRTOS APIs, never hardware.
#include <algorithm>
#include <cassert>
#include <iostream>
#include <limits>
#include "../src/main.cpp"

uint32_t mockMillis=1000;
int mockModes[40]{},mockLevels[40]{},mockAnalog[40]{};
std::vector<int> mockPinWrites,mockPinModes,mockAnalogReads;
HardwareSerial Serial,Serial1(1);
static uint32_t sequence=0;
static unsigned checks=0;
#define CHECK(expr) do { ++checks; if(!(expr)) { std::cerr<<"FAIL line "<<__LINE__<<": "<<#expr<<'\n';std::abort(); } } while(false)

static void freshMotor() {
  latestType1=Reply{};latestType1.hasStatus=true;latestType1.dataSize=3;
  lastStatus=lastTx=mockMillis;lastWheelBlocked=false;
  centerCheck=CenterCheck::Answered;
}
static std::string frame(uint32_t seq,uint8_t sensor,int mm=1000,Toolcart::Status status=Toolcart::STATUS_OK) {
  char bytes[64];
  CHECK(Toolcart::makeFrame(bytes,sizeof bytes,seq,sensor,{mm,status})>0);
  return bytes;
}
static void queue(const std::string& bytes) { for(uint8_t c:bytes)Serial1.incoming.push_back(c); }
static void sample(uint8_t id,int mm=1000,Toolcart::Status status=Toolcart::STATUS_OK) {
  queue(frame(sequence++,id,mm,status));serviceSensors();
}
static void clearSensors() { sample(1);sample(2);sample(3); }
static void prepare() {
  mockMillis=1000;sequence=0;
  camera=ToolcartCamera::Tracker{};
  sensorLimitsEnabled=TOOLCART_ENABLE_SENSOR_LIMITS != 0;panelProtectionReports=false;
  stage=Stage::Neutral;axis=AxisTrial{};stopHold=StopHold::None;
  shutdownPending=offUnconfirmed=false;diagnostic=Diagnostic::None;
  driveMode=DriveMode::App;appNeedsRelease=false;modeChangedAt=0;
  panelConnected=true;panelModeReports=false;panelSpeed=1;panelHorn=false;
  phoneConnected=true;phoneInput=PhoneInput{};forceStatus=false;
  panelStick.stick=localStick.stick=kTakeoverCenter;
  joystickCalibrated=true;joystickCenterX=joystickCenterY=2048;
  mockAnalog[34]=mockAnalog[35]=2048;joystickArm.reset();lastJoystickSample=0;
  sensorReceiver=ToolcartRx::Receiver{};obstacleLimiter=ToolcartMotion::ObstacleLimiter{};
  for(auto& filter:slowdownConfirmation)filter=ToolcartMotion::SlowdownConfirmation{};
  sensorDrainPending=false;sensorBacklogResets=0;lastSensorService=mockMillis;
  Serial1.incoming.clear();bus.incoming.clear();bus.outgoing.clear();Serial.output.clear();
  reader.reset();inhibitReplyOutstanding=false;missingInhibit=0;
  freshMotor();clearSensors();
}
struct Decoded { int x,y,pot;bool inhibit; };
static Decoded sent() {
  CHECK(bus.outgoing.size()>=10);
  const auto* f=&bus.outgoing[bus.outgoing.size()-10];
  CHECK(f[0]==0x60 && f[9]==0x0f && f[8]==checksum(f,8));
  return {((f[2]&127)<<3)|(f[4]&7),((f[1]&127)<<3)|((f[4]>>3)&7),
          ((f[3]&127)<<1)|((f[4]>>6)&1),(f[6]&8)!=0};
}
static PhoneInput phoneStick(char kind,int x,int y) {
  PhoneInput p;p.stickEvent=kind;p.x=x;p.y=y;p.stickAt=mockMillis;return p;
}
static void writeBle(const std::string& value) {
  BLECharacteristic c;c.value=value;PhoneWrites callback;
  static_cast<BLECharacteristicCallbacks&>(callback).onWrite(&c);servicePhone();
}
static void finishStop() {
  CHECK(axis.phase==AxisPhase::Restore);
  axis.sent=true;axis.requestedInhibit=true;
  Reply r;r.hasStatus=true;r.status=kDriveInhibited;r.dataSize=3;
  handleAxisReply(r,true,false);
  CHECK(axis.phase==AxisPhase::Idle);
  freshMotor();
}
static void joyTick(bool centered=true) {
  mockMillis+=20;freshMotor();
  // Normal 195 ms sensor revisit, simulated here with an even faster clear refresh.
  clearSensors();
  mockAnalog[34]=2048;mockAnalog[35]=centered?2048:0;
  serviceJoystick();
}

int main() {
  mockAnalog[34]=mockAnalog[35]=2048;setup();
  CHECK(Serial.baud==921600 && Serial1.baud==9600 && Serial1.rx==18 && Serial1.tx==19);
  CHECK(bus.baud==38400 && bus.configuration==SERIAL_8N2 && bus.rx==16 && bus.tx==17);
  CHECK(joystickCalibrated && driveMode==DriveMode::App);

  // Pure directional limits and hysteresis, using the actual motor stick endpoints.
  ToolcartMotion::ObstacleLimiter limits;
  ToolcartMotion::Observation obs[3]={{true,1000},{true,1000},{true,1000}};
  for(int mm=600;mm>=201;--mm) {
    obs[0].distanceMm=mm;limits.update(obs);
    const auto f=limits.apply(kWheelCommands[1].stick);
    CHECK(!f.blocked && f.permille==(mm>=500?1000:(mm-200)*1000/300));
    CHECK(f.stick.x>=499 && f.stick.x<=508 && f.stick.y>=524 && f.stick.y<=1023);
  }
  obs[0].distanceMm=200;limits.update(obs);
  CHECK(limits.apply(kWheelCommands[1].stick).blocked);
  CHECK(!limits.apply(kWheelCommands[2].stick).blocked); // Reverse away from front.
  CHECK(limits.apply(kWheelCommands[3].stick).blocked); // Turning checks both ends.
  obs[0].distanceMm=249;limits.update(obs);CHECK(limits.frontScale()==0);
  obs[0].distanceMm=250;limits.update(obs);CHECK(limits.frontScale()==166);
  obs[0]={false,-1};obs[1]={true,150};limits.update(obs);CHECK(limits.frontScale()==0);
  obs[0]={true,1000};obs[1]={true,240};limits.update(obs);CHECK(limits.frontScale()==0);
  obs[1]={true,1000};obs[2]={true,200};limits.update(obs);
  CHECK(limits.apply(kWheelCommands[2].stick).blocked);
  CHECK(!limits.apply(kWheelCommands[1].stick).blocked);
  obs[2]={false,-1};limits.update(obs);
  CHECK(limits.apply(ToolcartMotion::fromPercent(30,60)).blocked);
  CHECK(!limits.apply(kTakeoverCenter).blocked);
  CHECK(ToolcartJoystick::axisPercent(2048,2048,false)==0);
  CHECK(ToolcartJoystick::axisPercent(2228,2048,false)==0);
  CHECK(ToolcartJoystick::axisPercent(0,2048,true)==100);
  CHECK(ToolcartJoystick::axisPercent(4095,2048,false)==100);
  auto xy=ToolcartJoystick::normalize(4095,0,2048,2048,false,true);
  CHECK(xy.x>0 && xy.y>0 && xy.x*xy.x+xy.y*xy.y<=10000);
  ToolcartJoystick::CenterArm arm;
  arm.update(false,true,10);CHECK(!arm.armed());
  arm.update(true,true,20);arm.update(true,true,319);CHECK(!arm.armed());
  arm.update(true,true,320);CHECK(arm.armed());
  arm.update(false,true,340);CHECK(arm.armed());
  arm.update(false,false,350);CHECK(!arm.armed());
  arm.update(true,true,UINT32_MAX-100);arm.update(true,true,199);CHECK(arm.armed());

  // Actual outgoing Type 0: full / half command / stopped and inhibited.
  prepare();sample(1,500);applyPanelStick(phoneStick('J',0,100));
  CHECK(axis.phase==AxisPhase::Step);sendControl();auto d=sent();
  CHECK(d.x==499 && d.y==1023 && d.pot==51 && !d.inhibit);
  sample(1,350);sample(1,350);sample(1,350);sendControl();d=sent();
  CHECK(d.x==504 && d.y==773 && d.pot==51 && !d.inhibit);
  CHECK(std::string(remoteStatus())=="SLOWING");
  sample(1,200);CHECK(axis.phase==AxisPhase::Restore && stopHold==StopHold::Inhibited);
  sendControl();d=sent();CHECK(d.x==508 && d.y==524 && d.inhibit);
  clearSensors();finishStop();applyPanelStick(phoneStick('U',0,100));
  CHECK(axis.phase==AxisPhase::Idle && stopHold==StopHold::Inhibited);
  requestNeutral();applyPanelStick(phoneStick('U',0,100));CHECK(axis.phase==AxisPhase::Idle);
  applyPanelStick(phoneStick('J',0,100));CHECK(axis.phase==AxisPhase::Step);

  // Both front sensors block forward; rear permits forward but blocks reverse/turn.
  for(int id=1;id<=3;++id) {
    prepare();sample(id,190);
    CHECK(startWheel(kWheelCommands[id==3?1:2],true,Input::Usb,mockMillis));
    sendControl();CHECK(!sent().inhibit);
    prepare();sample(id,190);
    CHECK(!startWheel(kWheelCommands[id==3?2:1],true,Input::Usb,mockMillis));
    CHECK(stopHold==StopHold::Inhibited);
  }
  prepare();sample(3,-1,Toolcart::STATUS_NO_ECHO);
  CHECK(startWheel(kWheelCommands[1],true,Input::Usb,mockMillis));
  prepare();sample(1,-1,Toolcart::STATUS_NO_ECHO);
  CHECK(startWheel(kWheelCommands[1],true,Input::Usb,mockMillis));

  // Fresh NO_ECHO is permitted in every direction but remains NO_ECHO in diagnostics.
  for(int direction=1;direction<=4;++direction) {
    prepare();
    for(int id=1;id<=3;++id)sample(id,-1,Toolcart::STATUS_NO_ECHO);
    CHECK(obstacleLimiter.frontScale()==1000 && obstacleLimiter.rearScale()==1000);
    CHECK(startWheel(kWheelCommands[direction],true,Input::Usb,mockMillis));
    sendControl();CHECK(!sent().inhibit && appliedScale==1000);
    CHECK(sensorReceiver.sensor(2).reading.status==Toolcart::STATUS_NO_ECHO &&
          sensorReceiver.sensor(2).reading.distanceMm==-1);
    reportSensors();CHECK(Serial.output.find("REAR=NO_ECHO")!=std::string::npos);
  }
  // Other reported sensor faults still block the affected direction.
  for(auto fault:{Toolcart::STATUS_ECHO_HIGH,Toolcart::STATUS_OUTSIDE_WINDOW}) {
    for(int id=1;id<=3;++id) {
      prepare();sample(id,-1,fault);
      CHECK(!startWheel(kWheelCommands[id==3?2:1],true,Input::Usb,mockMillis));
    }
  }
  // Returning echoes still slow/stop. A later NO_ECHO clears the distance latch
  // but must not rearm a held control after the stop.
  prepare();sample(3,-1,Toolcart::STATUS_NO_ECHO);
  CHECK(startWheel(kWheelCommands[2],true,Input::Phone,mockMillis));
  sample(3,350);sample(3,350);sample(3,350);sendControl();CHECK(appliedScale==500 && !sent().inhibit);
  sample(3,200);CHECK(axis.phase==AxisPhase::Restore && stopHold==StopHold::Inhibited);
  sample(3,-1,Toolcart::STATUS_NO_ECHO);CHECK(obstacleLimiter.rearScale()==1000);
  finishStop();manualInput('B',Input::Phone,mockMillis);CHECK(axis.phase==AxisPhase::Idle);
  requestNeutral();manualInput('B',Input::Phone,mockMillis);CHECK(axis.phase==AxisPhase::Step);
  // NO_ECHO must also expire; no packet is different from a fresh no-echo packet.
  prepare();for(int id=1;id<=3;++id)sample(id,-1,Toolcart::STATUS_NO_ECHO);
  CHECK(startWheel(kWheelCommands[3],true,Input::Usb,mockMillis));
  mockMillis+=351;lastSensorService=mockMillis;serviceSensors();
  CHECK(axis.phase==AxisPhase::Restore && stopHold==StopHold::Inhibited);

  // Slowdown requires three distinct close samples from the SAME sensor.
  for(int id=1;id<=3;++id) {
    prepare();CHECK(startWheel(kWheelCommands[id==3?2:1],true,Input::Usb,mockMillis));
    sample(id,350);CHECK(slowdownConfirmation[id-1].count()==1);
    for(int repeat=0;repeat<30;++repeat) { updateObstacleLimits();sendControl();CHECK(appliedScale==1000); }
    // Replayed packets and fresh readings from other channels cannot confirm it.
    queue(frame(sequence-1,id,350));serviceSensors();
    CHECK(slowdownConfirmation[id-1].count()==1);
    for(int other=1;other<=3;++other)if(other!=id)sample(other,1000);
    CHECK(slowdownConfirmation[id-1].count()==1);
    sample(id,350);sendControl();CHECK(appliedScale==1000);
    sample(id,350);sendControl();CHECK(appliedScale==500 && !sent().inhibit);
    // One or two closer echoes cannot demand a stronger reduction.
    sample(id,250);sendControl();CHECK(appliedScale==500);
    sample(id,250);sendControl();CHECK(appliedScale==500);
    sample(id,250);sendControl();CHECK(appliedScale==166);
    // No echo clears the soft restriction and its confirmation history.
    sample(id,-1,Toolcart::STATUS_NO_ECHO);sendControl();CHECK(appliedScale==1000);
    sample(id,350);sample(id,350);sendControl();CHECK(appliedScale==1000);
    sample(id,500);sendControl();CHECK(appliedScale==1000 && slowdownConfirmation[id-1].count()==0);
    sample(id,350);sample(id,350);sendControl();CHECK(appliedScale==1000);
    sample(id,350);sendControl();CHECK(appliedScale==500);
  }
  // Alternating isolated front detections are not three hits from either sensor.
  prepare();sample(1,350);sample(2,350);sample(1,350);
  CHECK(obstacleLimiter.frontScale()==1000);
  sample(2,350);CHECK(obstacleLimiter.frontScale()==1000);
  sample(2,350);CHECK(obstacleLimiter.frontScale()==500);
  // Single near reading stops immediately, with raw 25 cm release hysteresis.
  for(int id=1;id<=3;++id) {
    prepare();startWheel(kWheelCommands[id==3?2:1],true,Input::Usb,mockMillis);
    sample(id,200);CHECK(axis.phase==AxisPhase::Restore && slowdownConfirmation[id-1].count()==1);
    sample(id,249);sample(id,249);
    CHECK((id==3?obstacleLimiter.rearScale():obstacleLimiter.frontScale())==0);
    sample(id,250);CHECK((id==3?obstacleLimiter.rearScale():obstacleLimiter.frontScale())==166);
  }
  // Faults and freshness expiration reset pending/confirmed soft evidence.
  prepare();sample(1,350);sample(1,350);sample(1,-1,Toolcart::STATUS_ECHO_HIGH);
  CHECK(slowdownConfirmation[0].count()==0 && obstacleLimiter.frontScale()==0);
  sample(1,350);CHECK(slowdownConfirmation[0].count()==1 && obstacleLimiter.frontScale()==1000);
  prepare();sample(1,350);sample(1,350);mockMillis+=351;lastSensorService=mockMillis;
  sample(1,350);CHECK(slowdownConfirmation[0].count()==1);
  prepare();sample(1,350);sample(1,350);++sequence;sample(2);
  CHECK(slowdownConfirmation[0].count()==0);
  // Frame-sequence rollover and unchanged sequences are handled independently of time.
  ToolcartMotion::SlowdownConfirmation rollover;
  rollover.observe(true,false,UINT32_MAX-1,350);
  rollover.observe(true,false,UINT32_MAX,350);
  CHECK(rollover.distanceMm()==500);
  rollover.observe(true,false,0,350);CHECK(rollover.distanceMm()==350);
  rollover.observe(true,false,0,250);CHECK(rollover.distanceMm()==350);

  // New samples, damaged frames, sequence gaps and stalled input cannot hide a stop.
  prepare();startWheel(kWheelCommands[1],true,Input::Usb,mockMillis);
  queue(frame(sequence++,1,150));queue(frame(sequence++,1,1000));serviceSensors();
  CHECK(axis.phase==AxisPhase::Restore);
  prepare();startWheel(kWheelCommands[1],true,Input::Usb,mockMillis);
  std::string bad=frame(sequence++,1);
  char& crcDigit=bad[bad.find('*')+1];crcDigit=crcDigit=='0'?'1':'0';
  queue(bad);queue(frame(sequence++,1));queue(frame(sequence++,2));queue(frame(sequence++,3));serviceSensors();
  CHECK(axis.phase==AxisPhase::Restore && sensorReceiver.stats().crcErrors>0);
  prepare();startWheel(kWheelCommands[1],true,Input::Usb,mockMillis);
  ++sequence;sample(1);clearSensors();CHECK(axis.phase==AxisPhase::Restore);
  prepare();startWheel(kWheelCommands[1],true,Input::Usb,mockMillis);
  sequence=0;sample(1);CHECK(axis.phase==AxisPhase::Restore && sensorReceiver.stats().resets==1);
  prepare();startWheel(kWheelCommands[1],true,Input::Usb,mockMillis);
  mockMillis+=351;lastSensorService=mockMillis; // Check expiry independent of a service stall.
  queue(frame(sequence++,1));queue(frame(sequence++,2));queue(frame(sequence++,3));serviceSensors();
  CHECK(axis.phase==AxisPhase::Restore);
  prepare();startWheel(kWheelCommands[1],true,Input::Usb,mockMillis);
  mockMillis+=100;queue(frame(sequence++,1));serviceSensors();
  CHECK(axis.phase==AxisPhase::Restore && sensorBacklogResets==1 && !sensorReceiver.allCurrentValid(mockMillis));
  prepare();startWheel(kWheelCommands[1],true,Input::Usb,mockMillis);
  queue(std::string(129,'x'));serviceSensors();
  CHECK(axis.phase==AxisPhase::Restore && sensorBacklogResets==1);
  prepare();startWheel(kWheelCommands[1],true,Input::Usb,mockMillis);
  queue("$partial");serviceSensors();mockMillis+=151;lastSensorService=mockMillis;
  serviceSensors();CHECK(axis.phase==AxisPhase::Restore);
  ToolcartRx::Receiver rx;for(char c:frame(7,1))rx.feed(c,100);
  for(char c:frame(7,1))rx.feed(c,450);
  CHECK(rx.fresh(0,450) && !rx.fresh(0,451) && rx.stats().duplicates==1);

  // Modes are explicit BLE/serial commands. SW is not configured or sampled.
  prepare();panelSpeed=5;startWheel(kWheelCommands[1],true,Input::Phone,mockMillis);
  writeBle("MODE JOY");
  CHECK(driveMode==DriveMode::Joystick && axis.phase==AxisPhase::Restore && panelSpeed==1);
  CHECK(!joystickArm.armed());finishStop();
  applyPanelStick(phoneStick('J',0,100));manualInput('F',Input::Usb,mockMillis);
  CHECK(axis.phase==AxisPhase::Idle);
  for(int i=0;i<20;++i)joyTick(false);
  CHECK(axis.phase==AxisPhase::Idle && !joystickArm.armed());
  for(int i=0;i<16;++i)joyTick(true);
  CHECK(joystickArm.armed() && std::string(remoteStatus())=="JOY READY");
  joyTick(false);CHECK(axis.phase==AxisPhase::Step && axis.owner==Input::Joystick);
  sendControl();CHECK(sent().y==1023 && !sent().inhibit);
  // Phone keep-alive cannot own or extend the local joystick lease.
  const uint32_t lastLocal=axis.lastInput;receivePhone('K',mockMillis+1);servicePhone();
  CHECK(axis.owner==Input::Joystick && axis.lastInput==lastLocal);
  receivePhone('N',mockMillis);servicePhone();
  CHECK(axis.phase==AxisPhase::Restore && !joystickArm.armed());finishStop();
  joyTick(false);CHECK(axis.phase==AxisPhase::Idle);
  for(int i=0;i<16;++i)joyTick(true);
  joyTick(false);
  CHECK(axis.phase==AxisPhase::Step);
  const Stick prior=localStick.stick;
  runCommand("MODE APP");
  CHECK(driveMode==DriveMode::App && appNeedsRelease && axis.phase==AxisPhase::Restore);
  CHECK(localStick.stick.x==prior.x && localStick.stick.y==prior.y);
  finishStop();applyPanelStick(phoneStick('J',0,100));CHECK(axis.phase==AxisPhase::Idle);
  receivePhone('N',mockMillis);servicePhone();
  applyPanelStick(phoneStick('J',0,100));CHECK(axis.phase==AxisPhase::Step);
  // Delayed commands stamped before the mode switch cannot start movement.
  prepare();runCommand("MODE JOY");mockMillis+=20;runCommand("MODE APP");requestNeutral();
  auto old=phoneStick('J',0,100);old.stickAt=mockMillis-1;applyPanelStick(old);
  CHECK(axis.phase==AxisPhase::Idle);

  // Loss of the active phone and control lease stop motion; local mode needs no phone.
  prepare();startWheel(kWheelCommands[1],true,Input::Phone,mockMillis);
  phoneInput.lost=true;servicePhone();CHECK(axis.phase==AxisPhase::Restore);
  prepare();setDriveMode(DriveMode::Joystick);requestNeutral();
  startWheel(localStick,true,Input::Joystick,mockMillis);
  phoneInput.lost=true;servicePhone();CHECK(axis.phase==AxisPhase::Step);
  prepare();startWheel(kWheelCommands[1],true,Input::Usb,mockMillis);
  mockMillis+=500;freshMotor();serviceBus();CHECK(axis.phase==AxisPhase::Restore);
  prepare();startWheel(kWheelCommands[1],true,Input::Usb,mockMillis);
  runCommand("OFF");CHECK(axis.shutdownAfter && axis.phase==AxisPhase::Restore);
  prepare();runCommand("BENCHSTEP");CHECK(axis.phase==AxisPhase::Idle);
  prepare();mockAnalog[35]=0;stage=Stage::Idle;runCommand("JOYCAL");CHECK(!joystickCalibrated);

  // Existing single-relay wake timing, Type 4 startup and center acknowledgement.
  prepare();stage=Stage::Idle;runCommand("ON");
  CHECK(stage==Stage::WakeForBoot && mockLevels[26]==HIGH);
  mockMillis+=299;serviceBus();CHECK(mockLevels[26]==HIGH);
  ++mockMillis;serviceBus();CHECK(stage==Stage::RelayRelease && mockLevels[26]==LOW);
  mockMillis+=20;serviceBus();CHECK(stage==Stage::Startup);
  serviceBus();
  const uint8_t originalStartup[]={0x74,0x81,0x85,0x8b,0x80,0x86,0xa2,0xa5,0x80,0xad,0x0f};
  CHECK(bus.outgoing.size()==sizeof originalStartup &&
        std::equal(bus.outgoing.begin(),bus.outgoing.end(),originalStartup));
  Reply bootReply;bootReply.powerUp=true;handleReply(bootReply,mockMillis);
  CHECK(stage==Stage::Neutral);
  mockMillis+=20;serviceBus();d=sent();
  CHECK(d.x==508 && d.y==524 && !d.inhibit);
  Reply centeredReply;centeredReply.hasStatus=true;centeredReply.dataSize=3;
  handleReply(centeredReply,mockMillis);CHECK(neutralReady());

  // Notification versions preserve the old app and give the new app a confirmed mode.
  prepare();writeBle("V");CHECK(panelConnected && !panelModeReports);
  writeBle("W");CHECK(panelModeReports);
  Notification n{"READY",1,19,true,false,false,false,false,false,false};
  CHECK(panelPayload(n)=="~1T0READY");n.modeReport=true;
  CHECK(panelPayload(n)=="^A1T0READY");n.joystickMode=true;
  CHECK(panelPayload(n)=="^J1T0READY");
  for(const char* s:{"FAULT","IDLE","POWERING OFF","STARTING","OFF UNCONFIRMED",
      "CENTERING","CHECKING CENTER","SLOWING","JOYSTICK","ONBOARD JOY","RESTRICTED",
      "TEMP DRIVE MOD","RELEASE TO REARM","DRIVE INHIBITED","JOY CAL NEEDED",
      "CENTER JOYSTICK","JOY READY","READY","WAITING FOR STATUS"}) {
    n.status=s;CHECK(panelPayload(n).size()<=20);
  }
  CHECK(std::find(mockPinModes.begin(),mockPinModes.end(),32)==mockPinModes.end());
  CHECK(std::find(mockPinWrites.begin(),mockPinWrites.end(),32)==mockPinWrites.end());
  for(int pin:mockAnalogReads)CHECK(pin==34 || pin==35);
  std::cout<<"PASS: "<<checks<<" assertions across thresholds, motor frames, UART faults, modes, joystick and BLE status.\n";
  return 0;
}
