#pragma once

#include <NimBLEDevice.h>

typedef std::function<void (NimBLECharacteristic*)> ReadWriteFunc;

template <size_t N>
class BLEServiceManager: public NimBLECharacteristicCallbacks {
  public:
    BLEServiceManager(NimBLEService* service);

    void onWrite(NimBLECharacteristic *pCharacteristic, NimBLEConnInfo& connInfo);
    void onRead(NimBLECharacteristic *pCharacteristic, NimBLEConnInfo& connInfo);

    virtual void begin();

  protected:
    void addReadWrite(const char* charUUID, ReadWriteFunc readFunc, ReadWriteFunc writeFunc, bool isNotify = false);
    void addNotify(const char* charUUID); 
    ReadWriteFunc authed(ReadWriteFunc f);
    void addCharacteristic(const char* charUUID, uint32_t mode, bool isNotify = false);
    static ReadWriteFunc doNothing;
    BLEService* service;
    
  private:
    uint8_t charCount = 0;
    const char* uuids[N];
    ReadWriteFunc readFuncs[N], writeFuncs[N];
};
