#define main originalRegressionMain
#include "test_integration.cpp"
#undef main

static std::string report() {
  forceStatus=true;
  publishStatus();
  Notification value{};
  CHECK(xQueueReceive(statusQueue,&value,0)==pdTRUE);
  return panelPayload(value);
}

int main() {
  CHECK(sensorLimitsEnabled);  // Shipping boot default.
  prepare();
  statusQueue=xQueueCreate(1,sizeof(Notification));
  writeBle("Z");
  const auto initial=report();
  CHECK(initial[0]=='!' && initial[1]=='A' && initial[4]=='1' && initial.substr(5)=="READY");
  sample(1,100);
  applyPanelStick(phoneStick('J',0,100));
  CHECK(axis.phase==AxisPhase::Idle && stopHold==StopHold::Inhibited);
  writeBle("SENSORS OFF");
  CHECK(!sensorLimitsEnabled && report().at(4)=='0');
  CHECK(stopHold==StopHold::Inhibited);
  writeBle("N");
  applyPanelStick(phoneStick('J',0,100));
  CHECK(axis.phase==AxisPhase::Step);
  writeBle("SENSORS ON");  // Still sees the close obstacle while bypassed.
  CHECK(sensorLimitsEnabled && axis.phase==AxisPhase::Restore);
  writeBle("SENSORS OFF");
  CHECK(sensorLimitsEnabled);
  finishStop();clearSensors();writeBle("N");
  applyPanelStick(phoneStick('J',0,100));
  writeBle("SENSORS OFF");  // Cannot disable during an active request.
  CHECK(sensorLimitsEnabled && axis.phase==AxisPhase::Step);
  writeBle("N");finishStop();
  writeBle("SENSORS OFF");writeBle("SENSORS OFF");
  CHECK(!sensorLimitsEnabled);
  writeBle("MODE CAMERA");sendControl();CHECK(sent().inhibit);
  phoneInput.lost=true;servicePhone();
  writeBle("Z");auto reconnected=report();
  CHECK(reconnected.substr(0,2)=="!C" && reconnected.at(4)=='0');
  writeBle("SENSORS ON");CHECK(report().at(4)=='1');
  writeBle("W");CHECK(report().at(0)=='^');
  vQueueDelete(statusQueue);statusQueue=nullptr;
  std::cout<<"PASS app ultrasonic switch: "<<checks<<" assertions\n";
}
