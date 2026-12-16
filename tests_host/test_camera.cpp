#define main originalRegressionMain
#include "test_integration.cpp"
#undef main
static uint32_t frameNumber=0;
static void cameraTick(int detected=1, int x=0, int y=35, bool answer=true) {
  mockMillis+=20;
  freshMotor();clearSensors();
  serviceCamera();
  if(answer && camera.pending) {
    char message[100];
    std::snprintf(message,sizeof message,"CAM2 %lu %lu %d %d %d",
      (unsigned long)camera.token,(unsigned long)++frameNumber,detected,x,y);
    runCommand(message);
    serviceCamera();
  }
}
static void startFollowing() {
  prepare();sensorLimitsEnabled=true;
  setDriveMode(DriveMode::Camera);
  for(int i=0;i<120;++i) cameraTick();
  CHECK(axis.phase==AxisPhase::Step && axis.owner==Input::Camera && camera.armed);
  CHECK(camera.y==35);
}
int main() {
  // Camera replies alone cannot take ownership in APP or JOY.
  prepare();for(int i=0;i<25;++i)cameraTick();
  CHECK(axis.phase==AxisPhase::Idle && !camera.armed);
  startFollowing();
  panelSpeed=5;sendControl();auto d=sent();
  auto expected=ToolcartMotion::fromPercent(0,35);
  CHECK(d.x==expected.x && d.y==expected.y && d.pot==51 && !d.inhibit);
  // No reset to full speed while turning. Every generated request stays bounded.
  for(int i=0;i<50;++i){cameraTick(1,15,35);sendControl();CHECK(sent().y<=expected.y);}
  // Loss gets a brief grace then bounded ramp to neutral; resumes on new frames.
  for(int i=0;i<50;++i)cameraTick(0,0,0);
  CHECK(camera.y==0 && axis.phase==AxisPhase::Restore && camera.armed);
  finishStop();for(int i=0;i<80;++i)cameraTick();
  CHECK(axis.phase==AxisPhase::Step);
  // Pi/USB stall expires independently of the motor's 500 ms input lease.
  for(int i=0;i<25;++i)cameraTick(0,0,0,false);
  CHECK(axis.phase==AxisPhase::Restore && camera.y==0 && camera.armed);
  sendControl();CHECK(sent().inhibit);finishStop();
  for(int i=0;i<80;++i)cameraTick();
  CHECK(axis.phase==AxisPhase::Step);
  // STOP latches even if fresh camera frames keep arriving.
  writeBle("N");CHECK(!camera.armed && axis.phase==AxisPhase::Restore);finishStop();
  for(int i=0;i<50;++i)cameraTick();
  CHECK(axis.phase==AxisPhase::Idle);
  setDriveMode(DriveMode::App);setDriveMode(DriveMode::Camera);
  for(int i=0;i<80;++i)cameraTick();
  CHECK(axis.phase==AxisPhase::Step);
  // Obstacle stop does not auto-resume after the obstacle clears.
  sample(1,100);CHECK(!camera.armed && axis.phase==AxisPhase::Restore);finishStop();
  for(int i=0;i<50;++i)cameraTick();
  CHECK(axis.phase==AxisPhase::Idle);
  startFollowing();mockMillis+=41;serviceCamera();
  CHECK(!camera.armed && axis.phase==AxisPhase::Restore);
  startFollowing();writeBle("D");CHECK(!camera.armed && axis.shutdownAfter);
  startFollowing();phoneInput.lost=true;servicePhone();CHECK(!camera.armed);
  startFollowing();setDriveMode(DriveMode::App);
  CHECK(!camera.armed && axis.phase==AxisPhase::Restore);finishStop();
  for(int i=0;i<50;++i)cameraTick();
  CHECK(axis.phase==AxisPhase::Idle);
  // STOP wins over a coalesced Camera mode command.
  prepare();phoneInput.neutral=true;phoneInput.modeRequest=4;servicePhone();
  CHECK(driveMode==DriveMode::App && !camera.armed);
  // Expired tokens, duplicate frames, oversized numbers and out-of-range requests.
  prepare();serviceCamera();const auto token=camera.token;
  runCommand("CAM2 999999999999999999999 1 1 0 35");CHECK(!camera.received);
  char line[100];std::snprintf(line,sizeof line,"CAM2 %lu 7 1 0 36",(unsigned long)token);
  runCommand(line);CHECK(!camera.received);
  std::snprintf(line,sizeof line,"CAM2 %lu 7 1 0 35",(unsigned long)token);
  mockMillis+=251;runCommand(line);CHECK(!camera.received);
  serviceCamera();std::snprintf(line,sizeof line,"CAM2 %lu 7 1 0 35",(unsigned long)camera.token);
  for(char c:std::string(line)+"\n") Serial.incoming.push_back(c);
  readCommands();readCommands();CHECK(camera.received);
  const auto stamp=camera.sampleAt;mockMillis+=100;serviceCamera();
  std::snprintf(line,sizeof line,"CAM2 %lu 7 1 0 35",(unsigned long)camera.token);
  runCommand(line);CHECK(camera.sampleAt==stamp);
  // Three observations needed to arm, wraparound-safe timeout and query.
  ToolcartCamera::Tracker t;t.reset(true,UINT32_MAX-100);
  for(int i=0;i<3;++i){uint32_t now=UINT32_MAX-100+i*100;t.query(now);
    CHECK(t.accept(t.token,i,1,0,35,now));CHECK(t.tracking==(i==2));}
  t.tick(600);CHECK(!t.fresh(600) && t.y==0);
  for(const char* state:{"CAM PAUSED","TARGET LOST","CAM READY","FOLLOWING"}) {
    Notification n{state,1,19,true,false,true,false,true,true,true};
    CHECK(panelPayload(n).size()<=20);
  }
  std::cout<<"PASS camera integration: "<<checks<<" assertions\n";
}
