#include "VDefines.h"
#include "VBluetooth.h"
/*#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEServer.h>*/
#include <NimBLEDevice.h>

String checkIfBluetoothIsEnabled(){

  String BleState = "";
  if(esp_bt_controller_get_status() == ESP_BT_CONTROLLER_STATUS_IDLE){
    BleState = BLE_STATUS_IDLE;
  } else if (esp_bt_controller_get_status() == ESP_BT_CONTROLLER_STATUS_INITED){
    BleState = BLE_STATUS_INITED;
  } else if(esp_bt_controller_get_status() == ESP_BT_CONTROLLER_STATUS_ENABLED){
    BleState = BLE_STATUS_ENABLED;
  } else if(esp_bt_controller_get_status() == ESP_BT_CONTROLLER_STATUS_NUM){
    BleState = BLE_STATUS_NUM;
  } else {
    BleState = ISSUE_GETTING_BLE_STATUS;
  }
  return BleState;
}