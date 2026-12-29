#include "keyFob.h"
#include "settings.h"
#include "state.h"
#include <BLEDevice.h>

static BLEScan* pBLEScan = nullptr;

void setupBLE() {
  BLEDevice::init("");
  pBLEScan = BLEDevice::getScan();
  pBLEScan->setActiveScan(false);  // passive scan saves power
  pBLEScan->setInterval(100);
  pBLEScan->setWindow(99);
}

int fobThreshold() {
  return (rtcDeviceState == STATE_DISARMED) ? BLE_RSSI_KEEP : BLE_RSSI;
}

bool scanForKeyFob(int minRssi) {
  bool found = false;

  BLEScanResults results = pBLEScan->start(BLE_SCAN_SECONDS, false);
  int seen = results.getCount();
  for (int i = 0; i < seen; i++) {
    BLEAdvertisedDevice device = results.getDevice(i);
    if (device.getAddress().toString() == KEYFOB_MAC_ADDRESS) {
      Serial.printf("Found key fob with RSSI: %d (needs > %d)\n", device.getRSSI(), minRssi);
      found = device.getRSSI() > minRssi;
      break;
    }
  }
  pBLEScan->clearResults();

  // "devices seen" tells us whether the scan itself works (phones, TVs etc. show up too)
  Serial.printf("%s (%d BLE devices seen)\n",
                found ? "🔵 BLE key fob: found" : "🔴 BLE key fob: not found", seen);
  return found;
}
