#define main previousRegressionMain
#include "test_integration.cpp"
#undef main
static void centeredInCamera() {
  freshMotor();sendControl();auto d=sent();
  CHECK(d.inhibit && d.x==508 && d.y==524);
}
int main() {
  CHECK(!sensorLimitsEnabled);
  // Drag magnitude never changes the phone motor request; selected speed does.
  for(int speed=1;speed<=5;++speed) {
    for(int radius:{13,14,30,65,100}) {
      prepare();panelSpeed=speed;applyPanelStick(phoneStick('J',0,radius));
      CHECK(axis.phase==AxisPhase::Step);sendControl();auto d=sent();
      CHECK(d.x==499 && d.y==1023 && d.pot==51*speed && !d.inhibit);
      applyPanelStick(phoneStick('U',0,12));CHECK(axis.phase==AxisPhase::Restore);
    }
  }
  for(int sx:{-1,1})for(int sy:{-1,1}) {
    auto a=ToolcartMotion::fromDirection(sx*15,sy*20);
    auto b=ToolcartMotion::fromDirection(sx*45,sy*60);
    CHECK(a.x==b.x && a.y==b.y);
  }
  prepare();applyPanelStick(phoneStick('U',0,100));CHECK(axis.phase==AxisPhase::Idle);
  applyPanelStick(phoneStick('J',0,0));CHECK(axis.phase==AxisPhase::Idle);
  applyPanelStick(phoneStick('J',0,12));CHECK(axis.phase==AxisPhase::Idle);
  // Entering Camera from active phone drive cancels pending input and inhibits.
  prepare();applyPanelStick(phoneStick('J',0,35));CHECK(axis.phase==AxisPhase::Step);
  phoneInput.stickEvent='U';phoneInput.y=100;phoneInput.stickAt=mockMillis;
  writeBle("MODE CAMERA");CHECK(driveMode==DriveMode::Camera);
  CHECK(axis.phase==AxisPhase::Restore && panelSpeed==1 && phoneInput.stickEvent==0);
  centeredInCamera();finishStop();
  CHECK(std::string(remoteStatus())=="CAMERA WAIT");
  for(Input owner:{Input::Usb,Input::Phone,Input::Joystick})
    CHECK(!startWheel(kWheelCommands[1],true,owner,mockMillis));
  for(int i=0;i<30;++i){joyTick(false);applyPanelStick(phoneStick('J',0,100));manualInput('F',Input::Usb,mockMillis);centeredInCamera();}
  CHECK(axis.phase==AxisPhase::Idle);
  runCommand("FWD");CHECK(axis.phase==AxisPhase::Idle);
  requestNeutral();centeredInCamera();CHECK(std::string(remoteStatus())=="CAM PAUSED");
  // Switching back requires a fresh release and start; updates cannot start.
  mockMillis+=20;writeBle("MODE APP");CHECK(appNeedsRelease);
  applyPanelStick(phoneStick('J',0,100));CHECK(axis.phase==AxisPhase::Idle);
  writeBle("N");applyPanelStick(phoneStick('U',0,100));CHECK(axis.phase==AxisPhase::Idle);
  freshMotor();applyPanelStick(phoneStick('J',0,35));CHECK(axis.phase==AxisPhase::Step);
  writeBle("MODE CAMERA");centeredInCamera();finishStop();
  writeBle("MODE JOY");for(int i=0;i<16;++i)joyTick();
  CHECK(joystickArm.armed());joyTick(false);CHECK(axis.phase==AxisPhase::Step);
  runCommand("MODE CAMERA");centeredInCamera();
  // Mode toggle includes all three; Stop does not arm camera or another source.
  prepare();writeBle("M");CHECK(driveMode==DriveMode::Joystick);
  writeBle("M");CHECK(driveMode==DriveMode::Camera);
  writeBle("M");CHECK(driveMode==DriveMode::App && appNeedsRelease);
  prepare();runCommand("MODE CAMERA");writeBle("D");CHECK(shutdownPending);
  prepare();writeBle("H");CHECK(!panelHorn);sendControl();CHECK(!(bus.outgoing[bus.outgoing.size()-5]&2));
  Notification n{"CAMERA WAIT",1,19,true,false,true,false,true,false,false};
  CHECK(panelPayload(n)=="^C1T0CAMERA WAIT" && panelPayload(n).size()<=20);
  // Existing stale-control and disconnected-phone stops remain enforced.
  prepare();applyPanelStick(phoneStick('J',0,20));phoneInput.lost=true;servicePhone();CHECK(axis.phase==AxisPhase::Restore);
  prepare();applyPanelStick(phoneStick('J',0,20));mockMillis+=500;freshMotor();serviceBus();CHECK(axis.phase==AxisPhase::Restore);
  std::cout<<"PASS three-mode/direction-only: "<<checks<<" assertions\n";
}
