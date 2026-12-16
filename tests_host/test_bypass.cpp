#define main originalRegressionMain
#include "test_integration.cpp"
#undef main
int main() {
 CHECK(!sensorLimitsEnabled);
 for(int direction=1;direction<=4;++direction) {
  prepare();sensorReceiver.invalidateReadings();updateObstacleLimits();
  CHECK(startWheel(kWheelCommands[direction],true,Input::Usb,mockMillis));
  serviceSensors();sendControl();CHECK(!sent().inhibit && appliedScale==1000);
  sample(1,100);sample(2,100);sample(3,100);
  CHECK(axis.phase==AxisPhase::Step);sendControl();CHECK(!sent().inhibit && appliedScale==1000);
  mockMillis+=351;lastSensorService=mockMillis;serviceSensors();
  CHECK(axis.phase==AxisPhase::Step);
  requestNeutral();CHECK(axis.phase==AxisPhase::Restore);
 }
 prepare();startWheel(kWheelCommands[1],true,Input::Phone,mockMillis);
 phoneInput.lost=true;servicePhone();CHECK(axis.phase==AxisPhase::Restore);
 prepare();startWheel(kWheelCommands[1],true,Input::Usb,mockMillis);
 mockMillis+=500;freshMotor();serviceBus();CHECK(axis.phase==AxisPhase::Restore);
 prepare();startWheel(kWheelCommands[1],true,Input::Usb,mockMillis);
 setDriveMode(DriveMode::Joystick);CHECK(axis.phase==AxisPhase::Restore);
 prepare();startWheel(kWheelCommands[1],true,Input::Usb,mockMillis);
 requestOff();CHECK(axis.shutdownAfter && axis.phase==AxisPhase::Restore);
 std::cout<<"PASS temporary bypass: "<<checks<<" assertions; sensor limits bypassed, neutral/mode/lease/disconnect/off retained.\n";
}
