#pragma once
#include <string>
#include "esp_gap_ble_api.h"
class BLECharacteristic;
class BLEServer;
class BLECharacteristicCallbacks {
 public: virtual ~BLECharacteristicCallbacks()=default;
 virtual void onWrite(BLECharacteristic*) {}
};
class BLEServerCallbacks {
 public: virtual ~BLEServerCallbacks()=default;
 virtual void onConnect(BLEServer*) {} virtual void onDisconnect(BLEServer*) {}
};
class BLESecurityCallbacks {
 public: virtual ~BLESecurityCallbacks()=default;
 virtual uint32_t onPassKeyRequest(){return 0;} virtual void onPassKeyNotify(uint32_t){}
 virtual bool onConfirmPIN(uint32_t){return false;} virtual bool onSecurityRequest(){return false;}
 virtual void onAuthenticationComplete(esp_ble_auth_cmpl_t){}
};
class BLE2902 {};
class BLECharacteristic {
 public:
 static constexpr int PROPERTY_WRITE=1,PROPERTY_NOTIFY=2;
 std::string value;
 BLECharacteristicCallbacks* callbacks=nullptr;
 std::string getValue(){return value;}
 void setValue(const std::string& s){value=s;}
 void setAccessPermissions(int){}
 void setCallbacks(BLECharacteristicCallbacks* cb){callbacks=cb;}
 void addDescriptor(BLE2902*){}
 void notify(){}
};
class BLEService {
 public:
 BLECharacteristic rx,tx;
 BLECharacteristic* createCharacteristic(const char*,int type){return type==1?&rx:&tx;}
 void start(){}
};
class BLEServer {
 public: BLEService service;BLEServerCallbacks* callbacks=nullptr;
 BLEService* createService(const char*){return &service;}
 void setCallbacks(BLEServerCallbacks* cb){callbacks=cb;}
};
class BLEAdvertising {
 public: void addServiceUUID(const char*){} void setScanResponse(bool){}
};
class BLEDevice {
 public: static void init(const char*){} static void setEncryptionLevel(int){}
 static void setSecurityCallbacks(BLESecurityCallbacks*){}
 static BLEServer* createServer(){static BLEServer server;return &server;}
 static BLEAdvertising* getAdvertising(){static BLEAdvertising advertising;return &advertising;}
 static void startAdvertising(){}
};
class BLESecurity {
 public: void setAuthenticationMode(int){} void setCapability(int){}
 void setInitEncryptionKey(int){} void setRespEncryptionKey(int){}
};
