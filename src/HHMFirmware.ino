#include <Arduino.h>
#include <ArduinoJson.h>
#include <WiFi.h>
#include <SPIFFS.h>
#include <FS.h>
#include <xxtea-iot-crypt.h>
#include <map>
#include "VDefines.h"
#include "VUtils.h"
#include "AccessPointManager.h"
#include "VRegistration.h"
#include "VInformationManager.h"
#include "VDeviceData.h"
#include "VAlertEngine.h"
#include "VResponseParser.h"
#include "VSensors.h"
#include "VDeviceModelSensorInfo.h"
#include "VCalibrationAPIExecution.h"
#include "VCalibrationSensorCalculation.h"
#include "VIndexInfo.h"
#include "VSingleIndexComponentInfo.h"
#include "VMemoryManagement.h"
#include <NimBLEDevice.h>
#include "VCalculation.h"
#include "VCommunication.h"
#include "VDelay.h"
// #include "VCmdLineInterface.h"
#include "VHandleGPIO.h"
#include "VImageUpgrade.h"
#include "VCrc.h"
#include "VCompensation.h"
#include <Wire.h>



/*#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEServer.h>
*/
#include "VBluetooth.h"

// BLEServer *pServer = NULL;
NimBLEServer *pServer;
NimBLECharacteristic *pCharacteristicForAuthentication;
NimBLECharacteristic *pCharacteristicToGetSSIDList;
NimBLECharacteristic *pCharacteristicToGetDeviceInfo;
NimBLECharacteristic *pCharacteristicToRestartDevice;

#define SERVICE_UUID "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define CharacteristicForAuthentication_UUID "beb5483e-36e1-4688-b7f5-ea07361b26a8"
#define CharacteristicToGetSSIDList_UUID "688091db-1736-4179-b7ce-e42a724a6a68"
#define CharacteristicToGetDeviceInfo_UUID "a106e661-8b0a-4301-aade-37db13e72a71"
#define CharacteristicToRestartDevice_UUID "85f2d0df-3f29-4e77-a0e7-b404e2fa86fa"
std::map<String, String> mapDeviceInfo;                                   // DeviceID, DeviceName, OwnerID, PostalID, VicinityType etc.
std::map<String, String> mapConnectionInfo;                               // WiFiSSID, SSIDPassword, URL etc.
std::map<String, CVSingleAlertSetting> mapAlertSettings;                  // Alert setting relevant to this device.
std::map<String, double> mapDeviceValues;                                 // Sensor Reading Values that have been read by this device.
std::map<String, CVDeviceModelSingleSensorInfo> mapDeviceModelSensorInfo; // Model Sensor Info Values that have been read by this device.
std::map<String, long> mapSensorSanityInterval;                           // To avoid glitch in a Sensor (sometimes for Temp/Hum it suddenly goes to Min Range).
std::map<String, uint32_t> mapCalibrationInfo;
std::map<String, double> mapCalibrationSensorValueInfo;

// Task handles
TaskHandle_t BuzzerTaskHandle;
// Task handles
TaskHandle_t LedTaskHandle;
// Task handles
TaskHandle_t SensorReadTaskHandle;
// Task handles
TaskHandle_t ButtonTaskHandle;



// bool gbIsConnectedToWifi = false;
// bool gbIsDeviceInAPMode = false;
bool bIsDeviceRegistered = false;

bool CalibrationStepInfoInvoke = false;

// Global flag to check Bluetooth status
bool isBTInitialized = false; 

// Flag to check if the device is in Calibration Mode
bool isIOTDevice = false;

// Flag for Firing the getAlertSettingsFromServer if the Alert Settings are found empty in SPIFFS.
// or if the getAlertSettingsFromServer API has never been fired then.If the Alert Settings are retreived/written successfully from/in SPIFFS,
// Then make the FiregetAlertSettingsFromServerAgain flag as false.
bool FiregetAlertSettingsFromServerAgain = true;
// Flag for Firing the getDeviceModelSensorInfoFromServer if the Device Model are found empty in SPIFFS.
// or if the getDeviceModelSensorInfoFromServer API has never been fired then. If the Device Model is retreived/written successfully from/in SPIFFS,
// Then make the FiregetDeviceModelSensorInfoFromServerAgain flag as false.
bool FiregetDeviceModelSensorInfoFromServerAgain = true;
// Flag for Firing the getVirusRiskIndexInfoFromServer if the Virus Risk Index Info are found empty in SPIFFS.
// or if the getVirusRiskIndexInfoFromServer API has never been fired then. If the Virus Risk Index Info is retreived/written successfully from/in SPIFFS,
// Then make the FiregetVirusRiskIndexInfoFromServerAgain flag as false.
bool FiregetVirusRiskIndexInfoFromServerAgain = true;
// Flag for Firing the getMouldRiskIndexInfoFromServer if the Mould Risk Index Info are found empty in SPIFFS.
// or if the getMouldRiskIndexInfoFromServer API has never been fired then. If the Mould Risk Index Info is retreived/written successfully from/in SPIFFS,
// Then make the FiregetMouldRiskIndexInfoFromServerAgain flag as false.
bool FiregetMouldRiskIndexInfoFromServerAgain = true;

/**************** FOR BACKUP *****************/
// Flag for sending the backed up data from device if any.
bool gbSendBackedUpData = false;
// When First HTTP fail occurs, then only start checking for Backed Up Data.
bool gbCheckForBackedUpData = false;

// Stop reading sensor data when the Webpage ie.192.168.4.1 is opened.
extern bool isWebPageAccessed;
// For the server to know whether it's fresh data or old Backlog data.
bool isBackLogData = false;

bool ResetBuzzer = false;

unsigned long glngSendDeviceDataTimer = 0;
unsigned long glngSendAlertLogTimer = 0;
unsigned long glngDailyCommonTaskTimer = 0;

DELAY objDataFiltrationDelay;
DELAY objAlertProcess;
DELAY objOtaUpdate;

esp32 esp32State;
esp32 buzzerState;
// DELAY objAPModeDelay;
DELAY objBTModeDelay;
DELAY objSendBackedUpData;

DELAY objCalibrationProcess;
DELAY objCalibrationWindow;
DELAY objinvokeCalibStepInfoAgain;

// RTC Correction will be done every 24 hrs.
DELAY objRTCcorrectionDelay;

DELAY objReadSensorReadingDelay;

DELAY objBuzzerStatusDelay;

String txStatus = "";
String AlertStatus = "";

String getstrRtcDate;
String getstrRtcTime;
String getstrRtcDateTime;
String getAlertTime;
String lstrRTCResult = "";
String lstrRTCResDeviceData = "";
uint32_t UNIXTimeStamp;

// Since its decided by user and sent from webpage, retreive from map.
uint8_t DataSendTimeInterval = 0;
uint8_t AlertSendTimeInterval = 1;

extern String strDeviceDataStatus;
extern bool Sensor_SHT41;
extern bool isSCD30CO2SensorConnected;

/******* FOR CALIBRATION *******/
extern bool isDevcinCalibrationMode;
// For Acknowledgement for Calibration.
bool isAckforcalibSent = false;
// For invoking getCurrentCalibStepInfo API again after 8 sec to check if user has pressed any button.
bool invokegetCalibStepInfoAgain = false;
// If two step gas is being measured, do not call any other API for calibration.Keep check timeout in that case.
extern bool BlockCaliAPIfor2StepGas;
// This flag checks whether sensor calculation has started or not.
bool hasSensorCalculationsBegun = false;
// Make the hasTimeOutOccuredduringSensorCal flag true if timeout occurs while a step was going on,after 30 minutes.
bool hasTimeOutOccuredDuringSensorCal = false;
// Make the hasTimeOutOccured flag true if timeout occurs after a step was completed,after 30 minutes.
bool hasTimeOutOccuredAfterSensorCal = false;
// Keep it Global because it's value will be required in every iteration.
String CalibRetVal = "";
String TimeoutRetVal = "";
uint8_t StatforInvokingfun;
String MeasuredParamName = "";
float UserInputStep1Val = 0.0f;
float UserInputStep2Val = 0.0f;
float UserInputStep3Val = 0.0f;
String CalibStepNumber = "";
String Step1StatusInfo = "";
String Step2StatusInfo = "";
String Step3StatusInfo = "";
float PostCalCalibOutput = 0.0f;
String StateBle = "";
String deviceIDToCheckForMissingInfo = "";
bool isDevicesDetailsMissing = false;
bool isBTEnabled = false;

// These functions have parameters passed in them so its declared here as function prototype.
void fillIndexInfoMapForParam(String instrParam, std::map<String, CVSingleIndexComponentInfo> &mapIndexInfo);
void debugPrintIndexInfoFromGlobalMap(std::map<String, CVSingleIndexComponentInfo> &inMapIndexInfo, String instrParamName);

// this flag is used for eliminating the lack between the received data.
static int DataLackflag = 0;
static int manipulationflag = 0;

class MyCallbacksForAuthentication : public NimBLECharacteristicCallbacks
{
  // ble_gap_conn_desc* desc

  void onWrite(NimBLECharacteristic *pCharacteristicForAuthentication)
  {
    // Read the message sent by the Mobile.
    bleString_t readAuthenticationMessage = pCharacteristicForAuthentication->getValue();

    Serial.println("readAuthenticationMessage");
    Serial.println(readAuthenticationMessage.c_str());

    bleString_t authenticationSuccessMessage = "VILISOSMARTHHM_11111111_OK";
    bleString_t authenticationFailedMessage = "AUTHENTICATION_FAILED";

    if ((!readAuthenticationMessage.empty() || readAuthenticationMessage != "" || readAuthenticationMessage.length() > 0) & (readAuthenticationMessage == "VILISOSMARTHHM_11111111"))
    {
      // if the message is authenticated then send this to the mobile.
      pCharacteristicForAuthentication->setValue(authenticationSuccessMessage);
    }
    else
    {
      // if the message is not the authenticated message then send this to the mobile.
      pCharacteristicForAuthentication->setValue(authenticationFailedMessage);
      // NimBLEDevice::getServer()->disconnect(desc->conn_handle);
    }
  }
};

class MyCallbacksToGetSSIDList : public NimBLECharacteristicCallbacks
{
  void onWrite(NimBLECharacteristic *pCharacteristicToGetSSIDList)
  {
    // Read the message sent by the Mobile.
    bleString_t getSSIDList = pCharacteristicToGetSSIDList->getValue();

    Serial.println("getSSIDList");
    Serial.println(getSSIDList.c_str());

    bleString_t getSSIDListFailedMessage = "ISSUE_IN_GETTING_SSID_LIST";

    if (getSSIDList.length() > 0 || getSSIDList != "" || !getSSIDList.empty())
    {
      // switch the device to station mode in order to scan the avaibale wifi near the device.
      String STAModeResult = switchDeviceToSTAMode();

      if (STAModeResult == STA_STATUS_SUCCESS)
      {
        // if there is success in switching the device to the station mode, then scan and get the available wifi near the device.
        String retrivedAvailableNetworks = getSSIDListOverBluetooth();

        Serial.println("retrivedAvailableNetworks");
        Serial.println(retrivedAvailableNetworks);

        if (retrivedAvailableNetworks != NULL || retrivedAvailableNetworks.length() > 0 || retrivedAvailableNetworks != "")
        {
          bleString_t allAvailableNetworks = retrivedAvailableNetworks.c_str();

          Serial.println("SSID list");
          // if the scanned wifi list is not empty then send the list to Mobile.
          pCharacteristicToGetSSIDList->setValue(allAvailableNetworks);
        }
        else
        {
          pCharacteristicToGetSSIDList->setValue(getSSIDListFailedMessage);
        }
      }
      else
      {
        pCharacteristicToGetSSIDList->setValue(getSSIDListFailedMessage);
      }
    }
    else
    {
      pCharacteristicToGetSSIDList->setValue(getSSIDListFailedMessage);
    }
  }
};

class MyCallbacksToGetDeviceInfo : public NimBLECharacteristicCallbacks
{
  void onWrite(NimBLECharacteristic *pCharacteristicToGetDeviceInfo)
  {
    // Read the message sent by the Mobile, the message is string json.
    bleString_t readDeviceInfo = pCharacteristicToGetDeviceInfo->getValue();

    Serial.println("The characteristic value was: ");
    Serial.println(readDeviceInfo.c_str());

    bleString_t GetDeviceInfoFailedMessage = "ISSUE_IN_SAVING_DEVICE_DETAILS";
    bleString_t GetDeviceInfoSPIFFFailedMessage = "SPIFFS_ISSUE";
    bleString_t GetDeviceInfoSecondPacketSucessMessage = "SECOND_PACKET_SUCCESS";
    bleString_t GetDeviceInfoFirstPacketSucessMessage = "FIRST_PACKET_SUCCESS";

    if (readDeviceInfo.length() > 0 || readDeviceInfo != "" || !readDeviceInfo.empty())
    {

      DeserializationError err;
      DynamicJsonDocument docGetDeviceInfo(1024);
      JsonObject objJsondocGetDeviceInfo;

      // the message received by the mobile is in the form of json string, Convert string to json object
      err = deserializeJson(docGetDeviceInfo, readDeviceInfo);
      if (err)
      {
        Serial.print("Error while converting Single Param AlertSettingJSON String to JSON Document. Error: ");
        Serial.println(err.c_str());
        pCharacteristicToGetDeviceInfo->setValue(GetDeviceInfoFailedMessage);
      }
      else
      {
        // get the converted json object.
        objJsondocGetDeviceInfo = docGetDeviceInfo.as<JsonObject>();

      
        String CurrentPacket = objJsondocGetDeviceInfo["CurrentPacket"];

        if (CurrentPacket.length() > 0 && CurrentPacket == "1")
        {
          // save all then device information and SSID and password into the SPIFF file.
          String lastRetrivedSuccessMessage = saveSSIDAndDeviceDetailsOverBluetooth(docGetDeviceInfo);
          // String lastRetrivedSuccessMessage = saveSSIDAndDeviceDetailsOverBluetooth(SSID, Password, DeviceName, EmailID, Pincode, RoomType, SeatsInToilet, ToiletID, ToiletSection);
          // String lastRetrivedSuccessMessage = saveSSIDAndDeviceDetailsOverBluetooth(SSID, Password, DeviceName, EmailID, Pincode, RoomType);
          if (lastRetrivedSuccessMessage == "SPIFFS_ISSUE")
          {
            pCharacteristicToGetDeviceInfo->setValue(GetDeviceInfoSPIFFFailedMessage);
          }
          else
          {
            // if the details are saved successfully in the SPIFF file then send the success message to the device.
            pCharacteristicToGetDeviceInfo->setValue(GetDeviceInfoFirstPacketSucessMessage);
          }
        }
        else if (CurrentPacket.length() > 0 && CurrentPacket == "2")
        {
          // save all then device information and SSID and password into the SPIFF file.
          String lastRetrivedSuccessMessage = saveSSIDAndDeviceDetailsOverBluetooth(docGetDeviceInfo);
          // String lastRetrivedSuccessMessage = saveSSIDAndDeviceDetailsOverBluetooth(SSID, Password, DeviceName, EmailID, Pincode, RoomType, SeatsInToilet, ToiletID, ToiletSection);
          // String lastRetrivedSuccessMessage = saveSSIDAndDeviceDetailsOverBluetooth(SSID, Password, DeviceName, EmailID, Pincode, RoomType);
          if (lastRetrivedSuccessMessage == "SPIFFS_ISSUE")
          {
            pCharacteristicToGetDeviceInfo->setValue(GetDeviceInfoSPIFFFailedMessage);
          }
          else
          {
            // if the details are saved successfully in the SPIFF file then send the success message to the device.
            pCharacteristicToGetDeviceInfo->setValue(GetDeviceInfoSecondPacketSucessMessage);
          }
        }
        else
        {
          pCharacteristicToGetDeviceInfo->setValue(GetDeviceInfoFailedMessage);
        }
      }
    }
    else
    {
      pCharacteristicToGetDeviceInfo->setValue(GetDeviceInfoFailedMessage);
    }
  }
};

class MyCallbacksToRestartDevice : public NimBLECharacteristicCallbacks
{
  void onWrite(NimBLECharacteristic *pCharacteristicToRestartDevice)
  {
    Serial.println("readMessageToToRestartDevice");

    // Restart the device when the message is sent by the mobile.
    delay(5000);
    // Restart the device so that it can use the new values entered by the user
    ESP.restart();
  }
};

// if the device is connected or disconnected then this callback function is called.
class OnConnectAndDisconnectDevice : public NimBLEServerCallbacks
{
  void onConnect(NimBLEServer *pserver)
  {
    Serial.println("Connection established");
  }

  // void onConnect(NimBLEServer* pServer) {
  //       Serial.println("Connection established");
  //       pServer->updateConnParams(desc->conn_handle, 24, 48, 0, 60);
  //   };

  void onDisconnect(NimBLEServer *pserver)
  {
    Serial.println("Disconnected");

    // if the Device is disconnected by the mobile side then start advertising again.
    NimBLEAdvertising *pAdvertising = pServer->getAdvertising();
    pAdvertising->start();
  }
};

void setup()
{  
  Serial.begin(115200); // Imp: Match Baud Rate with Monitor Speed present in Ini File

  psramInit();

  // Serial.println((String) "Memory available in PSRAM : " + ESP.getFreePsram());

  String lstrResult = "";

  String DEVICEID = getDeviceID();
  Serial.print("Device ID is: ");
  Serial.println(DEVICEID);

  // Init GPIO
  gpio_initGPIO();

  // Initialize SPIFFS so that files can be Read or Saved into it.
  // TODO: If initSPIFFS fails, Turn ON the LED (or give specific RGB color).
  // Wait for 10 seconds and Restart the Device.
  initSPIFFS();

  // Initialize CRC table
  command_Init_CRC32_Table();

  // Get the Device Information if it is present in SPIFFS file
  readDeviceInfoFromFile(mapDeviceInfo);

  // Save the current Firmware Version in a Map.
  mapDeviceInfo[FW_VER] = FW_VER_NUM;
  // Display Device-ID and FW-Ver on priority
  Serial.print("Device ID: ");
  // Serial.print(DEVICE);
  Serial.print(mapDeviceInfo[V_DEVICE_ID]);
  Serial.print(", Powered by FW Ver: ");
  Serial.println(mapDeviceInfo[FW_VER]);

  // Show the info of current image
  image_showRunningImage();

  // Get the Connection Information if it is present in SPIFFS file
  readConnectionInfoFromFile(mapConnectionInfo);
  // So that in production when a new firmware is flashed to a fresh device then device should automatically connect
  // to the hardcoded ie. available SSID and Password is also provided here.
  if (mapConnectionInfo[DEVC_NW_SSID].length() <= 0)
  {

    mapConnectionInfo[DEVC_NW_SSID] = "Viliso_2.4G";
    mapConnectionInfo[DEVC_NW_SSID_PASSWORD] = "shekhar19";
  }

  // Read Calibration info from Memory
  readCalibrationInfoFromFile(mapCalibrationInfo);

  // writeCalibDoubleValuesToFile(mapCalibrationSensorValueInfo);

  // Read Calibration Sensor Values info from Memory
  ReadCalibDoubleValuesFromFile(mapCalibrationSensorValueInfo);


  // Read Alert Settings from SPIFF File if it is present there
  readAlertSettingsFromFile(mapAlertSettings);

  // String strMeasuredParam = VMP_LPG;
  // String strSingleParamAlertSetting = "{\"Low\": null, \"High\": 2.0, \"Notify\": true}";

  // CVSingleAlertSetting lobjSingleAlertSetting;

  // if( lobjSingleAlertSetting.initializeObjectFromJsonString(strSingleParamAlertSetting) ) {
  //   // Fill the alert setting in global map to be used later
  //   mapAlertSettings[strMeasuredParam] = lobjSingleAlertSetting;
  // } else {
  //   Serial.println( "Should not happen. Error while converting Json String for Measured Param [" + 
  //     strMeasuredParam + "] to Alert Settings object." );
  //     // Skip this alert setting              
  // }

  // writeAlertSettingsToFile(mapAlertSettings);

  buzzerState.setCurrentState(ESP32_BUZZER_ALERT_ON);

  isIOTDevice = readDigitalPins();

  #if defined(IOT)
  {
    isIOTDevice = true;
  }
  #elif defined(BUZZER)
  {
    isIOTDevice = false;
  }
  #endif

  if(isIOTDevice)
  {
    Serial.println("User as selected the IOT Type so initializing all the required function and WIFI with BLE.");

    // Set the max datasets of sensor data that can be stored (108) in SPIFFS, when the wifi is down for the First File.
    mapCalibrationInfo[INDEX_LIMIT_FILE_ONE] = FILE_LIMIT_ONE;
    // For the Second File this limit will be (216).
    mapCalibrationInfo[INDEX_LIMIT_FILE_TWO] = FILE_LIMIT_TWO;
    // For the Third File this limit will be (324) which will be the max limit.
    mapCalibrationInfo[INDEX_LIMIT_FILE_THREE] = FILE_LIMIT_THREE;

    // // Initialize all Sensors
    sensor_initAllSensors();
    

    // Do not write in if condition.Else it takes the OLD URL stored in SPIFFS.
    mapConnectionInfo[DEVC_API_URL] = DEVICE_API_URL_VALUE;

    #ifdef DEVICE
      // Vivek: Now going to set Device ID & Auth Key during first calibration process
      // if( mapDeviceInfo.find(V_DEVICE_ID) == mapDeviceInfo.end() ) {
      mapDeviceInfo[V_DEVICE_ID] = DEVICE; // Macro, check VDefines.h for it's value
      //}

      // if( mapDeviceInfo.find(V_DEVICE_AUTH) == mapDeviceInfo.end() ) {
      mapDeviceInfo[V_DEVICE_AUTH] = KEY; // Macro, check VDefines.h for it's value
      //}
      // TODO: End: Delete this Block Once CRM is implemented.
      writeDeviceInfoToFile(mapDeviceInfo);

      Serial.println("Device ID and Device auth written in Spiffs");
    #endif

    // Debug print the values present in the above map
    debugPrintConnectionAndDeviceInfoFromGlobalMap();
    
    deviceIDToCheckForMissingInfo = mapDeviceInfo[V_DEVICE_ID];

    if (deviceIDToCheckForMissingInfo.length() <= 0)
    {
      // if the device ID is missing then set this flag to true.
      isDevicesDetailsMissing = true;
    }
    else
    {
      isDevicesDetailsMissing = false;
    }

    // Chcek if all necessary Deviceinfo and all connectioninfo are present.
    if (!ifAllDeviceConnectionConfigPresent())
    {

      if (mapDeviceInfo.find(V_DEVICE_ID) == mapDeviceInfo.end() ||
          mapDeviceInfo.find(V_DEVICE_AUTH) == mapDeviceInfo.end())
      {
        // If Device ID & Auth not present
        esp32State.setCurrentState(ESP32_MISSING_CONFIG);
        Serial.println("HHM-PT: Missing Device ID & Auth Key. Please configure.");
      }
      else if (mapConnectionInfo.find(DEVC_NW_SSID) == mapConnectionInfo.end() ||
              mapConnectionInfo.find(DEVC_NW_SSID_PASSWORD) == mapConnectionInfo.end() ||
              mapDeviceInfo.find(V_DEVICE_NAME) == mapDeviceInfo.end())
      {
        esp32State.setCurrentState(ESP32_WIFI_NOT_CONNECTED);
        Serial.println("HHM-PT: Missing WiFi config. Please configure.");
      }
    }
    else
    {
      // Serial.println("Firmware here.");
      // Connect to WiFi as required information is present
      if (connectToWifi(mapConnectionInfo[DEVC_NW_SSID], mapConnectionInfo[DEVC_NW_SSID_PASSWORD]) != STATUS_SUCCESS)
      {
        // Could not connect to WiFi. Need to connect to Access Point Mode
        esp32State.setCurrentState(ESP32_WIFI_NOT_CONNECTED);
      }
      else
      {
        // when the wifi is connected stop the bluetooth advertizing.
        // NimBLEAdvertising *pAdvertising = pServer->getAdvertising();
        // pAdvertising->stop();
        // BLEDevice::getAdvertising()->stop();

        // Connected to WiFI (i.e STA Mode)
        esp32State.setCurrentState(ESP32_WIFI_CONNECTED);

        // Once the Wifi is connected after reboot, send the backed up data immediately if any.
        gbSendBackedUpData = true;
        // Also the interval to send Backed Up Data will be of 1 minute so that there won't be any load on the Server.
        objSendBackedUpData.setDelay(BACK_UP_DATA_INTERVAL);
      }
    }

    if (esp32State.getCurrentState() == ESP32_WIFI_NOT_CONNECTED)
    {
      if (isDevicesDetailsMissing == true)
      {
        // if the device ID is missing and the flag is true then make the LED red.
        esp32State.setCurrentState(ESP32_BLUETOOTH_NOT_ENABLED);
        // setSpecifiedIndicatorColorForLED(LED_COLOR_RED);
      }
      else
      {

        BluetoothIntial();

        if (isBTEnabled == true)
        {

          // if the Bluetooth is turned on and the bluetooth state is BLE_STATUS_ENABLED then start the advertizing.
          NimBLEAdvertising *pAdvertising = pServer->getAdvertising();
          pAdvertising->start();

          // set the delay for bluetooth.
          objBTModeDelay.setDelay(ESP32_BT_MODE_DELAY);
          esp32State.setCurrentState(ESP32_BLUETOOTH_ENABLED);
          // Set the color of LED to Blue
          // setSpecifiedIndicatorColorForLED(LED_COLOR_BLUE);
        }
        else
        {
          esp32State.setCurrentState(ESP32_BLUETOOTH_NOT_ENABLED);
          // setSpecifiedIndicatorColorForLED(LED_COLOR_RED);
        }
      }

      // // Switch device to Access Point (AP) mode if WiFi connection failed.
      //     lstrResult = switchDeviceToAPServerMode(mapDeviceInfo);

      //     if (lstrResult != AP_STATUS_SUCCESS)
      //     {
      //       esp32State.setCurrentState(ESP32_AP_NOT_CONNECTED);

      //       Serial.println("Not able to connect to AP Server, nor in WiFi Mode. Please check ESP32.");

      //       // Keep LED Off to Indicate that the device is neither connected to WiFi nor is in AP Server Mode
      //       // digitalWrite(COMM_LED, LOW); // TODO: Show appropriate RGB color
      //       setSpecifiedIndicatorColorForLED(LED_COLOR_RED);
      //     }
      //     else
      //     {
      //       objAPModeDelay.setDelay(ESP32_AP_MODE_DELAY);
      //       esp32State.setCurrentState(ESP32_AP_CONNECTED);
      //       // Set the color of LED to Blue
      //       setSpecifiedIndicatorColorForLED(LED_COLOR_BLUE);

    }
    else if (esp32State.getCurrentState() == ESP32_WIFI_CONNECTED)
    {
      // This API will be fired first on reboot of the device only if DEVC_SHARE_FW_INFO Flag is true, meaning OTA is completed successfully.Hence, check for the Flag.
      if (mapCalibrationInfo[DEVC_SHARE_FW_INFO])
      {

        SendStatusForOTAUpdate();
      }

      // Register the device in order to save device info (OR Re-register, if
      // some of the info has changed in case the device was in AP mode)2
      lstrResult = registerDevice(mapConnectionInfo, mapDeviceInfo, mapCalibrationInfo);

      // Fetch Alert (user) setting from Server, if WifI connedtion is available and
      // store it into SPIFFS. If WifI connedtion is not available, read from SPIFFS.
      fillAlertSettingsMap();

      // String strMeasuredParam = VMP_LPG;
      // String strSingleParamAlertSetting = "{\"Low\": null, \"High\": 2.0, \"Notify\": true}";

      // CVSingleAlertSetting lobjSingleAlertSetting;

      // if( lobjSingleAlertSetting.initializeObjectFromJsonString(strSingleParamAlertSetting) ) {
      //   // Fill the alert setting in global map to be used later
      //   mapAlertSettings[strMeasuredParam] = lobjSingleAlertSetting;
      // } else {
      //   Serial.println( "Should not happen. Error while converting Json String for Measured Param [" + 
      //     strMeasuredParam + "] to Alert Settings object." );
      //     // Skip this alert setting              
      // }

      // Fetch Model Senosor (company setting & default range) setting from Server, if WifI available
      // and store it into SPIFFS, otherwise read from SPIFFS.
      fillDeviceModelSensorInfoMap();

      // Set the color of LED to Green
      // setSpecifiedIndicatorColorForLED(LED_COLOR_GREEN);

      // Set the time during the initialization itself as the battery might be re-inserted again and the time might have got reset.
      FiregetCurrentUTCDateTime();
    }

    // Since its decided by user and sent from webpage, retreive from map.
    DataSendTimeInterval = mapCalibrationInfo[DATA_FILTRATION_DELAY];
    if (DataSendTimeInterval == 0)
    {
      // Hard code it as 'one' ie, One minute because then if its a freshly flashed device, interval will be zero, and data will be sent to server in microseconds.
      DataSendTimeInterval = 1;
    }
    objDataFiltrationDelay.setDelay(DataSendTimeInterval * 60 * 1000);
  
  }
  else
  {
    // Initialize all Sensors
    sensor_initAllSensors();

    readAlertSettingsFromFile(mapAlertSettings);

    String strMeasuredParam = VMP_LPG;
    String strSingleParamAlertSetting = "{\"Low\": null, \"High\": 5.0, \"Notify\": true}";

    CVSingleAlertSetting lobjSingleAlertSetting;

    if( lobjSingleAlertSetting.initializeObjectFromJsonString(strSingleParamAlertSetting) ) {
      // Fill the alert setting in global map to be used later
      mapAlertSettings[strMeasuredParam] = lobjSingleAlertSetting;
    } else {
      Serial.println( "Should not happen. Error while converting Json String for Measured Param [" + 
        strMeasuredParam + "] to Alert Settings object." );
        // Skip this alert setting              
    }

    debugPrintAlertSettingsFromGlobalMap(); // TODO: Comment after testing

    esp32State.setCurrentState(ESP32_NON_IOT_MODE);
  }

  // Defining Alert checking interval, but firing interval
  // of any alarm is dependent on that particular item.
  objAlertProcess.setDelay(ALERT_PROCESSING_DELAY);
  alert_initAlertSystem();

  // Defining freq to check any OTA updation request
  objOtaUpdate.setDelay(OTA_UPDATION_DELAY);

  // RTC will be set again after completing 24 hrs period so that there won't be a lag in time.
  objRTCcorrectionDelay.setDelay(RTC_CORRECTION_DELAY);

  objReadSensorReadingDelay.setDelay(SENSOR_READING_DELAY);

  // Create a task that will run the buzzer based on levels
  xTaskCreate(
    BuzzerTask,          // Function that implements the task
    "Buzzer Task",       // Name of the task
    1000,                // Stack size in words
    NULL,                // Task input parameter
    1,                   // Priority of the task
    &BuzzerTaskHandle    // Task handle
  );

  xTaskCreate(
    LEDTask,          // Function that implements the task
    "Led Task",       // Name of the task
    1000,                // Stack size in words
    NULL,                // Task input parameter
    1,                   // Priority of the task
    &LedTaskHandle    // Task handle
  );

  //  xTaskCreate(
  //   SensorReadTask,          // Function that implements the task
  //   "Sensor Read Task",       // Name of the task
  //   4096,                // Stack size in words
  //   NULL,                // Task input parameter
  //   3,                   // Priority of the task
  //   &SensorReadTaskHandle    // Task handle
  // );

  // Serial.println((String) "Memory available in PSRAM : " + ESP.getFreePsram());

} //***************************End of Setup()*************************

void loop()
{

  if(isIOTDevice)
  {
    // String lstrResult = "";

    // See if DeviceId or Auth Key need to be read or not.
    ReadDeviceIDAuthKey();

    // Read the Rtc Time and update the variable/array every two second.
    lstrRTCResult = ReadRTCTime(getstrRtcDateTime, getstrRtcDate, getstrRtcTime);

    // if (esp32State.getCurrentState() == ESP32_AP_CONNECTED)
    if (esp32State.getCurrentState() == ESP32_BLUETOOTH_ENABLED)
    {
      // Device is AP Server Mode.
      // Listen to client requests
      // handleAPModeClient();

      // If all basic config is present and AP time out period is over.
      // if (ifAllBasicConfigPresent() && objAPModeDelay.isTimeOut())
      if (ifAllBasicConfigPresent() && objBTModeDelay.isTimeOut())
      {
        // isWebPageAccessed Flag is made false as the device has crossed 5 minute interval time.
        isWebPageAccessed = false;
        // Retry WiFi connectivity
        if (connectToWifi(mapConnectionInfo[DEVC_NW_SSID],
                          mapConnectionInfo[DEVC_NW_SSID_PASSWORD]) == STATUS_SUCCESS)
        {
          Serial.println("ESP32: moved to WiFi mode again");
          // Set the flag
          esp32State.setCurrentState(ESP32_WIFI_CONNECTED);
          
          // The most important call is 'coming out of AP Mode on first Reboot'.
          // Because there the SPIFFS might be empty as device never got connected to Wifi so these API's
          // ie.fillAlertSettingsMap, fillDeviceModelSensorInfoMap, fillVirusRiskIndexInfoMap,  fillMouldRiskIndexInfoMap,
          // will be fired in the above condition only if the SPIFFS doesn't have any Info of it.

          if (mapCalibrationInfo[DEVC_SHARE_FW_INFO])
          {

            SendStatusForOTAUpdate();
          }

          // Register the Device, may be its first time registration after Reboot.
          // registerDevice(mapConnectionInfo, mapDeviceInfo, mapCalibrationInfo);

          if (FiregetAlertSettingsFromServerAgain)
          {

            // Fetch Alert (user) setting from Server again.
            fillAlertSettingsMap();
          }
          else
          {

            Serial.println("Alert Settings already stored in SPIFFS.\r\n");
          }

          if (FiregetDeviceModelSensorInfoFromServerAgain)
          {

            // Fetch Model Senosor (company setting & default range) setting from Server again
            fillDeviceModelSensorInfoMap();
          }
          else
          {

            Serial.println("Device Model Info already stored in SPIFFS.\r\n");
          }

          // if the wifi is connected then stop the bluetooth advertizing.
          BluetoothDeinital();

          // Ideally once the Wifi has come up after the Internet went down, the backed up data should be sent immediately if any.Sometimes the wifi signal is only present
          // And there is no internet as such so unnecessarily the backup data will be sent every minute and the response will be HTTP_REQUEST_FAILED.
          // Again there will be unnecessary load on the Server so send the Backed up data only after the data/Alerts API Response is successfull.

          // Set the color of LED to Green
          // setSpecifiedIndicatorColorForLED(LED_COLOR_GREEN);
        }
        else
        {
          // If not successfull, try again after timeout period.
          // objAPModeDelay.setDelay(ESP32_AP_MODE_DELAY);
          // Serial.printf("ESP32: Tried WiFi, not successfull, ");
          // // Move to AP Mode again
          // if (switchDeviceToAPServerMode(mapDeviceInfo) ==
          //     AP_STATUS_SUCCESS)
          // {
          //   Serial.println("moved to AP-Mode again.\r\n");
          // }
          // else
          // {
          //   Serial.println("failed to move to AP-Mode also.\r\n");
          // }
          // If not successfull, try again after timeout period.
          objBTModeDelay.setDelay(ESP32_BT_MODE_DELAY);

          if (isDevicesDetailsMissing == true)
          {
            // if the device ID is missing and the flag is true then Make the LED red.
            esp32State.setCurrentState(ESP32_BLUETOOTH_NOT_ENABLED);
            // setSpecifiedIndicatorColorForLED(LED_COLOR_RED);
          }
          else
          {
            if (isBTEnabled == true)
            {
              // if the Bluetooth is turned on and the bluetooth state is BLE_STATUS_ENABLED then start the advertizing.
              NimBLEAdvertising *pAdvertising = pServer->getAdvertising();
              pAdvertising->start();
              Serial.println("Bluetooth Enabled.\r\n");
            }
            else
            {
              Serial.println("failed to Enable Bluetooth.\r\n");
            }
          }
        }
      }
    }
    else if (esp32State.getCurrentState() == ESP32_WIFI_CONNECTED)
    {
      // If Device is connected to Wifi
      // Check if any Http Post Request Failed because of WiFi connectivity.Even on first HTTP Fail, since esp32State.isTimeOut() is true, because
      // The Timer has not been set yet, on first HTTP Fail of data itself the attempt of connectivity will be done.So, it doesn't matter if the data Interval
      // Is increased, the attempt to connect will be of 1 minute only.But it will go on forever if txStatus doesn't become SUCCESS and that depends on data Interval.
      // Hence registerDevice fillDeviceModelSensorInfoMap will be unncessarily fired till txStatus doesn't become SUCCESS, which is a burden on the server.So these APIs won't be fired
      // on HTTP_REQUEST_FAILED as before that they have been fired anyways and data(eg. device model) is already in SPIFFS. The most important call 'coming out of AP Mode on first Reboot'
      // Because there the SPIFFS might be empty as device never got connected to Wifi so these API's will be fired in the above condition only.Exception is fillAlertSettingsMap, fillVirusRiskIndexInfoMap,
      // fillMouldRiskIndexInfoMap as it is a very critical case as its used to calculate alerts.
      // So if the SPIFFS never has any alert settings or RiskIndexInfo, then fire the getAlertSettingsFromServer API, getVirusRiskIndexInfoFromServer API, getMouldRiskIndexInfoFromServer API and fill the SPIFFS otherwise don't.

      if (ifAllBasicConfigPresent() &&
          txStatus.equals(DEVICE_API_RESPONSE_HTTP_REQUEST_FAILED) &&
          esp32State.isTimeOut())
      {
        // i.e Flag is set, but in reality WiFi not connected
        Serial.println("ESP32: WiFi Connectivity error in STA Mode");
        // Try to connect to WiFi again
        if (connectToWifi(mapConnectionInfo[DEVC_NW_SSID],
                          mapConnectionInfo[DEVC_NW_SSID_PASSWORD]) == STATUS_SUCCESS)
        {
          // if the wifi is connected then stop the bluetooth advertizing.
          NimBLEAdvertising *pAdvertising = pServer->getAdvertising();
          pAdvertising->stop();


          // If success, reset the no of attempt.
          esp32State.resetAttemptNo();
          // Set the flag
          esp32State.setCurrentState(ESP32_WIFI_CONNECTED);

          // This API will be fired first on reboot of the device only if DEVC_SHARE_FW_INFO Flag is true, meaning OTA is completed successfully.Hence, check for the Flag.
          if (mapCalibrationInfo[DEVC_SHARE_FW_INFO])
          {
            SendStatusForOTAUpdate();
          }

          if (FiregetAlertSettingsFromServerAgain)
          {

            // Fetch Alert (user) setting from Server again.
            fillAlertSettingsMap();
          }
          else
          {

            Serial.println("Alert Settings already stored in SPIFFS.\r\n");
          }

          // Ideally once the Wifi has come up after the Internet went down, the backed up data should be sent immediately if any.Sometimes the wifi signal is only present
          // And there is no internet as such so unnecessarily the backup data will be sent every minute and the response will be HTTP_REQUEST_FAILED.
          // Again there will be unnecessary load on the Server so send the Backed up data only after the data/Alerts API Response is successfull.

          // Set the color of LED to Green
          // setSpecifiedIndicatorColorForLED(LED_COLOR_GREEN);
          Serial.println("ESP32: WiFi reconnected");
        }
        else
        {
          // If not succeed, increase no of attempt.
          esp32State.increaseAttemptNo();

          // If max attempt
          if (esp32State.isMaxAttempt())
          {
            esp32State.resetAttemptNo();
            Serial.println("ESP32: Max attempt to reconnect WiFi");

            // // Switch to AP mode
            // if (switchDeviceToAPServerMode(mapDeviceInfo) ==
            //     AP_STATUS_SUCCESS)
            // {
            // Set the flag
            //   esp32State.setCurrentState(ESP32_AP_CONNECTED);
            //   // Set the color of LED to Blue
            //   setSpecifiedIndicatorColorForLED(LED_COLOR_BLUE);
            //   // Set the Delay period, during which ESP32 will be in AP Mode only
            //   objAPModeDelay.setDelay(ESP32_AP_MODE_DELAY);
            //   Serial.println("ESP32: Switched to AP mode");
            // }
            // else
            // {
            //   esp32State.setCurrentState(ESP32_AP_NOT_CONNECTED);
            //   setSpecifiedIndicatorColorForLED(LED_COLOR_RED);
            // }
            if (isDevicesDetailsMissing == true)
            {
              // if the device ID is missing and the flag is true then Make the LED red.
              esp32State.setCurrentState(ESP32_BLUETOOTH_NOT_ENABLED);
              // setSpecifiedIndicatorColorForLED(LED_COLOR_RED);
            }
            else
            {
              // Serial.println("Initial the BLE2");
              // initial the BLE Since the Device is no connecting to the WIFI
              BluetoothIntial();

              if (isBTEnabled == true)
              {
                // if the Bluetooth is turned on and the bluetooth state is BLE_STATUS_ENABLED then start the advertizing.
                NimBLEAdvertising *pAdvertising = pServer->getAdvertising();
                pAdvertising->start();
                esp32State.setCurrentState(ESP32_BLUETOOTH_ENABLED);
                // Set the color of LED to Blue
                // setSpecifiedIndicatorColorForLED(LED_COLOR_BLUE);
                objBTModeDelay.setDelay(ESP32_BT_MODE_DELAY);
              }
              else
              {
                esp32State.setCurrentState(ESP32_BLUETOOTH_NOT_ENABLED);
                // setSpecifiedIndicatorColorForLED(LED_COLOR_RED);
                
              }
            }
          }
        }
        // Set the Delay period again
        esp32State.setDelay(RETRY_WIFI_CONN_DELAY);
      }
    }
    else
    {
      // Device is neither connected to WiFi nor is in AP Server Mode
      // Serial.println("Neither connected to WiFi nor in AP Server Mode, please check ESP32");
      // setSpecifiedIndicatorColorForLED(LED_COLOR_RED);

      // Try AP mode again, if all basic info present.
      if (ifAllBasicConfigPresent())
      {
        // if (switchDeviceToAPServerMode(mapDeviceInfo) ==
        //     AP_STATUS_SUCCESS)
        // {
        //   // Set the flag
        //   esp32State.setCurrentState(ESP32_AP_CONNECTED);
        //   // Set the color of LED to Blue
        //   setSpecifiedIndicatorColorForLED(LED_COLOR_BLUE);
        //   Serial.println("ESP32: Switched to AP mode from blank state");
        // }
        if (isDevicesDetailsMissing == true)
        {
          // if the device ID is missing and the flag is true then Make the LED red.
          esp32State.setCurrentState(ESP32_BLUETOOTH_NOT_ENABLED);
          // setSpecifiedIndicatorColorForLED(LED_COLOR_RED);
        }
        else
        {
          // Serial.println("Initial the BLE3");
          // initial the BLE Since the Device is no connecting to the WIFI
          BluetoothIntial();

          if (isBTEnabled == true)
          {

            // if the Bluetooth is turned on and the bluetooth state is BLE_STATUS_ENABLED then start the advertizing.
            NimBLEAdvertising *pAdvertising = pServer->getAdvertising();
            pAdvertising->start();
            esp32State.setCurrentState(ESP32_BLUETOOTH_ENABLED);
            // Set the color of LED to Blue
            // setSpecifiedIndicatorColorForLED(LED_COLOR_BLUE);
          }
        }
      }
    }
    
    if (gpio_readGPIO() == ESP32_MODE_SW_ENABLED)
    {
    // Move to AP Mode, if its in STA mode
      // if (esp32State.getCurrentState() != ESP32_AP_CONNECTED)
      // start advertizing if the bluetooth is ON.
      if (esp32State.getCurrentState() != ESP32_BLUETOOTH_ENABLED)
      {
        if (isDevicesDetailsMissing == true)
        {
          // if the device ID is missing and the flag is true then Make the LED red.
          esp32State.setCurrentState(ESP32_BLUETOOTH_NOT_ENABLED);
          // setSpecifiedIndicatorColorForLED(LED_COLOR_RED);
        }
        else
        {

          if(!isBTEnabled)
          {
            Serial.println("BLE is not Initial, so initializing the BLE");
            // initial the BLE Since the Device is no connecting to the WIFI
            BluetoothIntial();

            if (isBTEnabled == true)
            {
              Serial.println("Starting the Server and flag ");
              // if the Bluetooth is turned on and the bluetooth state is BLE_STATUS_ENABLED then start the advertizing.
              NimBLEAdvertising *pAdvertising = pServer->getAdvertising();
              pAdvertising->start();
              esp32State.setCurrentState(ESP32_BLUETOOTH_ENABLED);
              // Set the color of LED to Blue
              // setSpecifiedIndicatorColorForLED(LED_COLOR_BLUE);
              objBTModeDelay.setDelay(ESP32_BT_MODE_DELAY);
            }
            else
            {
              esp32State.setCurrentState(ESP32_BLUETOOTH_NOT_ENABLED);
            }
          }
          else
          {
            Serial.println("BLE is Initail, So not need of Initalization");
          }
          
        }
      }

      if(buzzerState.getCurrentState() == ESP32_BUZZER_ALERT_OFF)
      {
        buzzerState.setCurrentState(ESP32_BUZZER_ALERT_ON);
      }
    }
    else if(gpio_readGPIO() == DOUBLE_PRESS_DETECTED)
    {
      Serial.println("Reset for Alert Button is Press");
      if(buzzerState.getCurrentState() == ESP32_BUZZER_ALERT_ON)
      {
        buzzerState.setCurrentState(ESP32_BUZZER_ALERT_OFF);
        objBuzzerStatusDelay.setDelay(BUZZER_PAUSE_DELAY);
      }

    }

    //Check for the Alert Buzzer On or OFF
    if(buzzerState.getCurrentState() == ESP32_BUZZER_ALERT_OFF)
    {
      if(objBuzzerStatusDelay.isTimeOut())
      {
        buzzerState.setCurrentState(ESP32_BUZZER_ALERT_ON);
      }
    }

    // If all config are present, then only process sensor's data
    if (ifAllBasicConfigPresent())
    {

      String lstrResult = "";

      // If it is the interval for Daily 24 hour task, then do those tasks
      // first. (Note: Currently there is only one task to get updated
      // alertSettings, but we can have more tasks in future)
      if ((millis() - glngDailyCommonTaskTimer) > DAILY_COMMON_TASK_INTERVAL)
      {
        // Register the Device, may be its first time registration after Reboot.
        registerDevice(mapConnectionInfo, mapDeviceInfo, mapCalibrationInfo);

        // Fill alert settings map by getting from server.
        // Also save in SPIFFS if successfully retrieved from server.
        // If alert settings not received successfully from server then retrieve
        // the same from SPIFFS (if already saved earlier in SPIFFS).
        fillAlertSettingsMap();

        // Fill Device Model SensorInfo map by getting from server.
        // Also save in SPIFFS if successfully retrieved from server.
        // If Device Model SensorInfo not received successfully from server then retrieve
        // the same from SPIFFS (if already saved earlier in SPIFFS).
        fillDeviceModelSensorInfoMap();

        // Note the current time in the DailyTaskTimer
        glngDailyCommonTaskTimer = millis();
      }

      // Start comment from here.
      // Get Sensor Readings
      // If the Webpage ie.192.168.4.1 is Accessed when the device is in AP Mode, then do not read sensor data.
      // Otherwise, the wifi scannning doesn't work if sensor reading is done simulataneously.
      if (!isWebPageAccessed)
      {
        if(objReadSensorReadingDelay.isTimeOut())
        {
          objReadSensorReadingDelay.setDelay(IOT_SENSOR_READING_DELAY);
          // Get Sensor Readings..we might comment this too in calibration mode, for now let it be as it is.
          sensor_getSensorReadings(mapDeviceValues);
        }

        // For Calibration Mode, we are blocking executing of SendDeviceData and SendAlerts API even alerts wont be calculated.
        if (!isDevcinCalibrationMode)
        {

          // Calculate Avg and other Statistics @ 1Min interval and send to server
          if (objDataFiltrationDelay.isTimeOut())
          {
            // Since its decided by user and sent from webpage, retreive from map.
            DataSendTimeInterval = mapCalibrationInfo[DATA_FILTRATION_DELAY];
            if (DataSendTimeInterval == 0)
            {
              // Hard code it as 'one' ie, One minute because then if its a freshly flashed device, interval will be zero, and data will be sent to server in microseconds.
              // Also retreive the interval again from Map because user can change data interval any time, so pick the updated data interval.No need to reboot device.
              DataSendTimeInterval = 15;
            }
            if (DataLackflag == 1 && manipulationflag == 0)
            {
              objDataFiltrationDelay.setDelay((DataSendTimeInterval * 60 * 1000) - 30 * 1000);
              manipulationflag = 1;
            }
            else if (DataLackflag == 2)
            {
              objDataFiltrationDelay.setDelay(DataSendTimeInterval * 60 * 1000);
              DataLackflag = 0;
              manipulationflag = 0;
            }
            else
            {
              objDataFiltrationDelay.setDelay(DataSendTimeInterval * 60 * 1000);
            }

            // Calculate avg value and copy to buffer
            sensor_calculateNCollectReadings(mapDeviceValues);

            // Send to Server
            Serial.println("Normal Data sending to Server");

            // Also store the RTC Status in a separate variable so that there is no timing mismatch for RTC status for storing backup data.
            lstrRTCResDeviceData = lstrRTCResult;
            isBackLogData = false;
            txStatus = sendDeviceDataToServer(mapConnectionInfo, mapDeviceInfo, mapDeviceValues, getstrRtcDateTime, lstrRTCResDeviceData, isBackLogData);
            // If we get HTTP failed when there is no wifi, and RTC time is not corrupted, then save the sensor data in SPIFFS.
            // if ((txStatus == DEVICE_API_RESPONSE_HTTP_REQUEST_FAILED) && (lstrRTCResDeviceData == RTC_DATE_TIME_VALID))
            // {
            //   // Start checking for Backed Up Data only when the gbCheckForBackedUpData flag is true after flashing new code.
            //   gbCheckForBackedUpData = true;
            //   mapCalibrationInfo[CHECK_BACKUP_DATA] = 1;
            //   Serial.println("The check for BackUp Data Flag has been made true");
            //   writeCalibrationInfoToFile(mapCalibrationInfo);
            //   // Now the wifi has gone down, so then do not send backed up data.
            //   gbSendBackedUpData = false;
            //   SaveSensorDataInSPIFFS(getstrRtcDate, getstrRtcTime);
            // }

            // Since the data interval is changed according to the user preferance, send the backup data immediately after Device Data is sent successfully.
            // In this way, even if data interval is for 30-45 mins, if Device Data is sent successfully, then send backup data immediately too.
            if (!gbSendBackedUpData)
            {

              if (txStatus == DEVICE_API_RESPONSE_SUCCESS_CODE)
              {
                // Once the Wifi has come up after the Internet went down, send the backed up data immediately if any.
                gbSendBackedUpData = true;
              }
            }

            // Print Time in Min
            Serial.println();
            // Read the current RTC time and display it on serial.
            PrintRtcTime(getstrRtcDateTime, UNIXTimeStamp);
            Serial.print("Time(Min): ");
            Serial.println(millis() / DATA_SERIAL_DISPLAY_DELAY);
          }

          // Check all Alarms and if there is any valid case, fire it and also trigger a normal data send to server
          if (objAlertProcess.isTimeOut())
          {
            objAlertProcess.setDelay(AlertSendTimeInterval * 15 * 1000);

            AlertStatus = alert_handleAllActiveAlerts(mapConnectionInfo, mapDeviceInfo, mapAlertSettings, mapDeviceValues, mapDeviceModelSensorInfo, getstrRtcDateTime, getAlertTime, lstrRTCResult);

            if (AlertStatus == STATUS_SUCCESS)
            {
              Serial.println("Sending Data to Server after sending Alert");

              isBackLogData = false;
              txStatus = sendDeviceDataToServer(mapConnectionInfo, mapDeviceInfo, mapDeviceValues, getAlertTime, lstrRTCResult, isBackLogData);

              // Since the data interval is changed according to the user preferance, send the backup data immediately after successful data after alerts too.
              // In this way, even if data interval is for 30-45 mins, if data after alerts is successfull, then send backup data immediately too.
              if (!gbSendBackedUpData)
              {

                if (txStatus == DEVICE_API_RESPONSE_SUCCESS_CODE)
                {
                  // Once the Wifi has come up after the Internet went down, send the backed up data immediately if any.
                  gbSendBackedUpData = true;
                }
              }
            }
          }

          // Check for OTA updates at every OTA_UPDATION_DELAY interval
          if (objOtaUpdate.isTimeOut())
          {
            objOtaUpdate.setDelay(OTA_UPDATION_DELAY);

            if (image_isNewFWAvailable())
            {

              Serial.println("New FW is available for updates.");
              // Now ask for clearance to download the new bin.
              if (image_getClearanceToDownloadBin(mapConnectionInfo, mapDeviceInfo) == STATUS_SUCCESS)
              {

                // Got clearance, now download vi-bin file.
                image_upgradeFirmware();
              }
              else
              {
                Serial.println("Didn't receive clearance from Server to download vi-bin file.");
              }
            }
          }
        }
        else
        {

          if (objCalibrationProcess.isTimeOut())
          {

            objCalibrationProcess.setDelay(CALIBRATION_PROCESSING_DELAY);

            // Do not send any other API while calibration of 2 step gas is going ON.
            if (!BlockCaliAPIfor2StepGas)
            {
              // The Device has been set to Calibration Mode.Start executing those APIs of calibration now.
              MoveDevicetoCalibrationMode();
            }
            else
            {
              // TODO: Need to check if this fun again points to 2 Step gas again and again.
              BeginSensorCalibration(mapCalibrationInfo, mapCalibrationSensorValueInfo, mapConnectionInfo, mapDeviceInfo, MeasuredParamName, UserInputStep1Val, UserInputStep2Val, UserInputStep3Val, CalibStepNumber, Step1StatusInfo, Step2StatusInfo, Step3StatusInfo, PostCalCalibOutput);
            }
            // Start the timer at the start itself ie. acknowledgement part and once ack is sent it is not executed again.So the timer too won't be reset again, so that there won't be immediate timeout in the void loop.
            if (objCalibrationWindow.isTimeOut())
            {

              // Various conditions to Fire Timeout API are written in the function below.
              FireTimeoutforCalibration();
            }
          }
        }
      }
    }

    // Check if any CLI request...don't comment it for now.
    // cli_processCMD(mapDeviceInfo, mapCalibrationInfo, mapCalibrationSensorValueInfo);

    // Start checking for Backed Up Data on First HTTP Fail, which means there is backed Up Data where CHECK_BACKUP_DATA is also made true.
    // Once the Wifi comes up, then send the Backed Up Data at every 3 Second if CHECK_BACKUP_DATA is true.
    // if (mapCalibrationInfo[CHECK_BACKUP_DATA])
    // {

    //   gbCheckForBackedUpData = true;
    // }
    // else
    // {

    //   gbCheckForBackedUpData = false;
    // }
    // if (gbCheckForBackedUpData && gbSendBackedUpData && objSendBackedUpData.isTimeOut() && !isDevcinCalibrationMode)
    // {

    //   // If Wifi has come up and the CHECK_BACKUP_DATA is true then only send the Back Up Data after every 1 minute.
    //   RetrieveAndSendSensorDataFromSPIFFS();
    //   objSendBackedUpData.setDelay(BACK_UP_DATA_INTERVAL);
    // }

    // RTC will be set again after completing 24 hrs period so that there won't be a lag in time.
    if (objRTCcorrectionDelay.isTimeOut())
    {
      objRTCcorrectionDelay.setDelay(RTC_CORRECTION_DELAY);
      FiregetCurrentUTCDateTime();
    }
  }
  else
  {
    // See if DeviceId or Auth Key need to be read or not.
    ReadDeviceIDAuthKey();

    if(objReadSensorReadingDelay.isTimeOut())
    {
      objReadSensorReadingDelay.setDelay(SENSOR_READING_DELAY);
      // Get Sensor Readings..we might comment this too in calibration mode, for now let it be as it is.
      sensor_getSensorReadings(mapDeviceValues);
    }

    //Reset butoon for the ALert to Check
    if(gpio_readGPIO() == ESP32_MODE_SW_ENABLED)
    {
      Serial.println("Button is Press for AP Mode");
    }
    else if(gpio_readGPIO() == DOUBLE_PRESS_DETECTED)
    {
      Serial.println("Reset for Alert Button is Press");
      if(buzzerState.getCurrentState() == ESP32_BUZZER_ALERT_ON)
      {
        buzzerState.setCurrentState(ESP32_BUZZER_ALERT_OFF);
        objBuzzerStatusDelay.setDelay(BUZZER_PAUSE_DELAY);
        Serial.println("Timer Set for the BUZZER OFF");
      }

    }

    //Check for the Alert Buzzer On or OFF
    if(buzzerState.getCurrentState() == ESP32_BUZZER_ALERT_OFF)
    {
      //If the Reset Time is Done Then again Set the Alert HIGH
      if(objBuzzerStatusDelay.isTimeOut())
      {
        buzzerState.setCurrentState(ESP32_BUZZER_ALERT_ON);
      }
    }
  }

} //***************************End of loop()*************************

bool ifAllBasicConfigPresent()
{
  if (mapDeviceInfo.size() <= 0 || mapConnectionInfo.size() <= 0 ||
      mapConnectionInfo.find(DEVC_NW_SSID) == mapConnectionInfo.end() ||
      mapConnectionInfo.find(DEVC_NW_SSID_PASSWORD) == mapConnectionInfo.end())
  {
    return false;
  }
  else
  {
    return true;
  }
}

bool ifAllDeviceConnectionConfigPresent()
{
  if (mapDeviceInfo.size() <= 0 || mapConnectionInfo.size() <= 0 ||
      mapDeviceInfo.find(V_DEVICE_ID) == mapDeviceInfo.end() ||
      mapDeviceInfo.find(V_DEVICE_AUTH) == mapDeviceInfo.end() ||
      mapConnectionInfo.find(DEVC_NW_SSID) == mapConnectionInfo.end() ||
      mapConnectionInfo.find(DEVC_NW_SSID_PASSWORD) == mapConnectionInfo.end())
  {
    return false;
  }
  else
  {
    return true;
  }
}

String fillAlertSettingsMap()
{
  String lstrResult = "";
  // Now keep the variables separate as HTTP can fail while gettings alerts from server ie. when getAlertSettingsFromServer is fired.
  // So the old data will be retreived from SPIFFS and the lstrResult will show SUCCESS which is wrong. So keep the variable separate 'lstrSPIFFSStatResult'
  // And check this variable if new Alert Settings have been written or not. In case of HTTP Failure, this variable will be blank as lstrResult will get updated then.
  String lstrSPIFFSStatResult = "";

  // Get latest Alert Settings from the Server
  lstrResult = getAlertSettingsFromServer(mapConnectionInfo, mapDeviceInfo, mapAlertSettings);
  if (lstrResult != STATUS_SUCCESS)
  {
    // Get Device Alert Settings failed. (Error already printed in the called function).
    Serial.println("Alert Setting could not be retrieved from the Server. Trying to retrieve the same from SPIFF file.");

    // Read Alert Settings from SPIFF File if it is present there
    lstrResult = readAlertSettingsFromFile(mapAlertSettings);
    if (lstrResult != STATUS_SUCCESS)
    {

      Serial.println("Should never happen. Alert Setting could neither be retrieved from Server nor from SPIFF file. Making the FiregetAlertSettingsFromServerAgain as true.");
      // MapAlertSettings will be empty or will be partially filled. (If partially filled, whatever alert setting
      // is available in it, will be used in the 'Loop')
      FiregetAlertSettingsFromServerAgain = true;
    }
    else if (lstrResult == STATUS_SUCCESS)
    {

      Serial.println("Successfully retreived the Alert Settings from SPIFF file. Making the FiregetAlertSettingsFromServerAgain as false.");
      FiregetAlertSettingsFromServerAgain = false;
    }
  }
  else
  {
    // Get Device Alert Settings Successful.
    Serial.println("Alert Setting successfully retrieved from the Server. Save the same to SPIFF file.");

    // Write the Alert Settings retrieved from Server to SPIFF File.
    lstrSPIFFSStatResult = writeAlertSettingsToFile(mapAlertSettings);
    if (lstrSPIFFSStatResult != STATUS_SUCCESS)
    {

      Serial.println("Failed to Write the Alert Settings retrieved from Server to SPIFF file. Making the FiregetAlertSettingsFromServerAgain as true.");
      FiregetAlertSettingsFromServerAgain = true;
      // No other actions can be taken.
    }
    else if (lstrSPIFFSStatResult == STATUS_SUCCESS)
    {

      Serial.println("Successfully written the Alert Settings retrieved from Server to SPIFF file. Making the FiregetAlertSettingsFromServerAgain as false.");
      FiregetAlertSettingsFromServerAgain = false;
    }

  } // If 'AlertSetting' not received from Server

  debugPrintAlertSettingsFromGlobalMap(); // TODO: Comment after testing

  // Return the SPIFFS Status whether the New Alert Settings have been written or not.
  return lstrSPIFFSStatResult;
}

void fillDeviceModelSensorInfoMap()
{
  String lstrResult = "";

  // Get latest Model Sensor Information for the Device from the Server
  lstrResult = getDeviceModelSensorInfoFromServer(mapConnectionInfo, mapDeviceInfo, mapDeviceModelSensorInfo);
  if (lstrResult != STATUS_SUCCESS)
  {

    // Get Device Model Sensor Information failed. (Error already printed in the called function).
    Serial.println("Device Model Information could not be retrieved from the Server. Trying to retrieve the same from SPIFF file.");

    // Read Device Model Sensor Information from SPIFF File if it is present there
    lstrResult = readDeviceModelSensorInfoFromFile(mapDeviceModelSensorInfo);
    if (lstrResult != STATUS_SUCCESS)
    {

      Serial.println("Should never happen. Model Information could neither be retrieved from Server nor from SPIFF file. Making the FiregetDeviceModelSensorInfoFromServerAgain as true.");
      // mapDeviceModelSensorInfo will be empty or will be partially filled. (If partially filled, whatever Model Sensor Infomation
      // is available in it, will be used in the 'Loop')
      FiregetDeviceModelSensorInfoFromServerAgain = true;
    }
    else if (lstrResult == STATUS_SUCCESS)
    {

      Serial.println("Model Information retrieved from SPIFF file. Making the FiregetDeviceModelSensorInfoFromServerAgain as false.");
      FiregetDeviceModelSensorInfoFromServerAgain = false;
    }
  }
  else
  {

    // Get Device Model Sensor Infomation Successful.
    Serial.println("Device Model Infomation successfully retrieved from the Server. Save the same to SPIFF file.");

    // Write the Device Model Sensor Information retrieved from Server to SPIFF File.
    lstrResult = writeDeviceModelSensorInfoToFile(mapDeviceModelSensorInfo);
    if (lstrResult != STATUS_SUCCESS)
    {

      Serial.println("Failed to Write the Device Model Infomation retrieved from Server to SPIFF file. Making the FiregetDeviceModelSensorInfoFromServerAgain as true.");
      FiregetDeviceModelSensorInfoFromServerAgain = true;
      // No other actions can be taken.
    }
    else if (lstrResult == STATUS_SUCCESS)
    {

      Serial.println("Successfully Written the Device Model Infomation retrieved from Server to SPIFF file. Making the FiregetDeviceModelSensorInfoFromServerAgain as false.");
      FiregetDeviceModelSensorInfoFromServerAgain = false;
    }

  } // If 'Model Sensor Information' not received from Server

  debugPrintDeviceModelSensorInfoFromGlobalMap(); // TODO: Comment after testing
}

// This function is used to fill the Index Information maps for the specified parameters (for eg. VirusRiskIndex-VRI, MouldRiskIndex-MRI etc).
// It will first try to retreive the latest information from the server, then fill the map and also store this information in SPIFFS (for
// later use).
// However if it is not able to retreive this information from server due to some issues (for eg. Wifi), then it will try to
// load this information into the map directly from the SPIFFS (assuming that the information was already stored into SPIFFS earlier).
void fillIndexInfoMapForParam(String instrParam, std::map<String, CVSingleIndexComponentInfo> &mapIndexInfo)
{
  String lstrResult = "";
  bool FiregetIndexInfoFromServerAgain = false;

  // Get Index Information for specified Parameter from the Server
  lstrResult = getIndexComponentsForSpecifiedParamFromServer(mapConnectionInfo, mapDeviceInfo, mapIndexInfo, instrParam);
  if (lstrResult != STATUS_SUCCESS)
  {

    // Since getting the Index Info from Server was not successful, we will clear the mapIndexInfo just in case it is
    // partially filled. This way we will avoid calculating the wrong index.
    mapIndexInfo.clear();

    // Get Index Information failed. (Error already printed in the called function).
    Serial.println("Index Information for Param [" + instrParam + "] could not be retrieved from the Server. Trying to retrieve the same from SPIFF file.");

    // Read Index Information from SPIFF File if it is present there.
    lstrResult = readIndexInfoFromFile(mapIndexInfo, instrParam);
    if (lstrResult != STATUS_SUCCESS)
    {

      // Since getting the Index Info from SPIFFS was also not successful, we will clear the mapIndexInfo just in case it is
      // partially filled. This way we will avoid calculating the wrong index.
      mapIndexInfo.clear();

      Serial.println("Should never happen. Index Information for Parameter [" + instrParam + "] could neither be retrieved from Server nor from SPIFF file. Making the FiregetIndexInfoFromServerAgain as true.");
      // mapIndexInfo will be totally filled in case there are no errors otherwise it will be already cleared by the functions called above in case there are any errors.
      FiregetIndexInfoFromServerAgain = true;
    }
    else if (lstrResult == STATUS_SUCCESS)
    {

      Serial.println("Index Information retrieved from SPIFF file. Making the FiregetIndexInfoFromServerAgain as false.");
      FiregetIndexInfoFromServerAgain = false;
    }
  }
  else
  {

    // Get Index Infomation Successful.
    Serial.println("Index Infomation successfully retrieved from the Server. Save the same to SPIFF file.");

    // Write the Index Information retrieved from Server to SPIFF File.
    lstrResult = writeIndexInfoToFile(mapIndexInfo, instrParam);
    if (lstrResult != STATUS_SUCCESS)
    {

      Serial.println("Failed to Write the Index Infomation retrieved from Server to SPIFF file. Making the FiregetIndexInfoFromServerAgain as true.");
      FiregetIndexInfoFromServerAgain = true;
      // No other actions can be taken.
    }
    else if (lstrResult == STATUS_SUCCESS)
    {

      Serial.println("Successfully Written the Index Infomation retrieved from Server to SPIFF file. Making the FiregetIndexInfoFromServerAgain as false.");
      FiregetIndexInfoFromServerAgain = false;
    }

  } // If 'Index Information' not received from Server.

  // Depending on the type of Parameter (VRI,MRI,etc) set or unset the flag for retreiving the Index Info from Server again.
  if (instrParam.equals(VMP_VRI))
  {
    FiregetVirusRiskIndexInfoFromServerAgain = FiregetIndexInfoFromServerAgain;
  }
  else if (instrParam.equals(VMP_MRI))
  {
    FiregetMouldRiskIndexInfoFromServerAgain = FiregetIndexInfoFromServerAgain;
  }
  else
  {
    Serial.println("Should not happen. Specified Parameter [" + instrParam + "] is not an Index Param.");
  }

  debugPrintIndexInfoFromGlobalMap(mapIndexInfo, instrParam);
}

void debugPrintConnectionAndDeviceInfoFromGlobalMap()
{

  std::map<String, String>::iterator itKeyValue;
  std::map<String, uint32_t>::iterator row;
  std::map<String, double>::iterator itrow;

  #ifdef TYPE
    Serial.println("Printing Device Info from global map: START");
    for (itKeyValue = mapDeviceInfo.begin(); itKeyValue != mapDeviceInfo.end(); itKeyValue++)
    {
      Serial.println(itKeyValue->first + ":" + itKeyValue->second);
    }
    Serial.println("Printing Device Info from global map: END");

    Serial.println("Printing Connection Info from global map: START");
    for (itKeyValue = mapConnectionInfo.begin(); itKeyValue != mapConnectionInfo.end(); itKeyValue++)
    {
      Serial.println(itKeyValue->first + ":" + itKeyValue->second);
    }
    Serial.println("Printing Connection Info from global map: END");
  #endif

  Serial.println("Printing Calibration Info from global map: START");
  for (row = mapCalibrationInfo.begin(); row != mapCalibrationInfo.end(); row++)
  {
    Serial.print(row->first + ":");
    Serial.printf("%x\r\n", row->second);
  }
  Serial.println("Printing Calibration Info from global map: END");

  Serial.println("Printing Sensor Calibration Info from global map: START");
  for (itrow = mapCalibrationSensorValueInfo.begin(); itrow != mapCalibrationSensorValueInfo.end(); itrow++)
  {
    Serial.print(itrow->first + ":");
    Serial.printf("%0.5f\r\n", itrow->second);
  }
  Serial.println("Printing Sensor Calibration Info from global map: END");
}

void debugPrintAlertSettingsFromGlobalMap()
{

  std::map<String, CVSingleAlertSetting>::iterator itAlertSettings;

  String lstrMeasuredParam;
  String lstrSingleAlertSettingJsonString;

  Serial.println("Printing Alert Settings after reading from global map: START");

  for (itAlertSettings = mapAlertSettings.begin(); itAlertSettings != mapAlertSettings.end(); itAlertSettings++)
  {

    lstrMeasuredParam = itAlertSettings->first; // Key is Measured Param
    lstrSingleAlertSettingJsonString = itAlertSettings->second.toJsonString();

    Serial.println(lstrMeasuredParam + ":" + lstrSingleAlertSettingJsonString);
  }

  Serial.println("Printing Alert Settings after reading from global map: END");
}

void debugPrintAlertValuesFromGlobalMap()
{

  std::map<String, CVSingleAlertSetting>::iterator itAlertSettings;

  String lstrMeasuredParam;
  String isAlarmSet, lowCutoff, highCutoff, isLowNull, isHighNull;

  Serial.println("Printing Alert Values after reading from global map: START");

  for (itAlertSettings = mapAlertSettings.begin(); itAlertSettings != mapAlertSettings.end(); itAlertSettings++)
  {

    lstrMeasuredParam = itAlertSettings->first; // Key is Measured Param

    isAlarmSet = String(itAlertSettings->second.canNotify());

    lowCutoff = String(itAlertSettings->second.getLow());
    highCutoff = String(itAlertSettings->second.getHigh());

    isLowNull = String(itAlertSettings->second.isLowNull());
    isHighNull = String(itAlertSettings->second.isHighNull());

    Serial.println(lstrMeasuredParam + ":" + isAlarmSet + ", " +
                   lowCutoff + ":" + isLowNull + ", " +
                   highCutoff + ":" + isHighNull);
  }

  Serial.println("Printing Alert Values after reading from global map: END");
}

void debugPrintDeviceModelSensorInfoFromGlobalMap()
{

  std::map<String, CVDeviceModelSingleSensorInfo>::iterator itDeviceModelSensorInfo;

  String lstrMeasuredParam;
  String lstrDeviceModelSensorInfoJsonString;

  Serial.println("Printing Device Model Sensor Info after reading from global map: START");

  for (itDeviceModelSensorInfo = mapDeviceModelSensorInfo.begin(); itDeviceModelSensorInfo != mapDeviceModelSensorInfo.end(); itDeviceModelSensorInfo++)
  {

    lstrMeasuredParam = itDeviceModelSensorInfo->first; // Key is Measured Param
    lstrDeviceModelSensorInfoJsonString = itDeviceModelSensorInfo->second.toJsonString();

    Serial.println(lstrMeasuredParam + ":" + lstrDeviceModelSensorInfoJsonString);
  }

  Serial.println("Printing Device Model Sensor Info after reading from global map: END");
}

void debugPrintIndexInfoFromGlobalMap(std::map<String, CVSingleIndexComponentInfo> &inMapIndexInfo, String instrParamName)
{

  std::map<String, CVSingleIndexComponentInfo>::iterator itIndexInfo;

  String lstrMeasuredParam;
  String lstrIndexInfoJsonString;

  Serial.println("Printing Index Info for Param [" + instrParamName + "] after reading from global map: START");

  for (itIndexInfo = inMapIndexInfo.begin(); itIndexInfo != inMapIndexInfo.end(); itIndexInfo++)
  {

    lstrMeasuredParam = itIndexInfo->first; // Key is Measured Param
    lstrIndexInfoJsonString = itIndexInfo->second.toJsonString();

    Serial.println(lstrMeasuredParam + ":" + lstrIndexInfoJsonString);
  }

  Serial.println("Printing Index Info for Param [" + instrParamName + "] after reading from global map: END");
}

void MoveDevicetoCalibrationMode()
{

  // STEP '1':
  // By default the Acknowledgement sent will be false.
  if (!isAckforcalibSent)
  {

    // Start the timer at the start itself, so that there won't be timeout in the void loop.
    objCalibrationWindow.setDelay(CALIBRATION_WINDOW);
    Serial.println("Calibration started.Opening calibration window of 1 hr");

    // Since it's in calibration mode, keep the LED Colour as raspberry.
    setSpecifiedIndicatorColorForLED(LED_COLOR_RASPBERRY);

    CalibRetVal = sendAcknowledgementForCalibration(mapConnectionInfo, mapDeviceInfo);
    if (CalibRetVal != STATUS_SUCCESS)
    {
      // If 'SUCCESS' is not received, print the error message.
      Serial.println("Could not receive 'SUCCESS' for Acknowledgement for Calibration");
      Serial.println(CalibRetVal);
    }
    else
    {
      // If 'SUCCESS' is received, execute the next API:getCurrentCalibStepInfo
      Serial.println("Received 'SUCCESS' for Acknowledgement for Calibration.Executing the next API, getCurrentCalibStepInfo.isAckforcalibSent Flag is made true,Ack won't be sent again.");
      // Acknowledgement has been sent successfully, so make the flag true now.
      isAckforcalibSent = true;
    }
  }

  // STEP '2':
  // If Ack sent successfully is true and call getCalibrationStepInfo for the first time.
  if (isAckforcalibSent && !invokegetCalibStepInfoAgain)
  {

    CalibRetVal = getCalibrationStepInfo(mapConnectionInfo, mapDeviceInfo, StatforInvokingfun, MeasuredParamName, UserInputStep1Val, UserInputStep2Val, UserInputStep3Val, CalibStepNumber, Step1StatusInfo, Step2StatusInfo, Step3StatusInfo, PostCalCalibOutput);
    if ((CalibRetVal == STATUS_SUCCESS) && !StatforInvokingfun)
    { //(&& Params are present)
      // If we get 'SUCCESS' then only go further for Sensor Calibration.Else, if we get blank param or user didn't invoke then keep a window of 1 hr
      // and keep pinging every 8 sec.Suppose we get Param Name and Value, then pass those to the function below for sensor calculations.
      if (MeasuredParamName == VMP_NO2)
      {

        // These timers should not get reset.Anyways since we are blocking these APIs after encountering 2 Step gas, they won't get reset.
        StartTimersforTwoStepCaliGases();
      }
      else if (((MeasuredParamName == VMP_CO) || (MeasuredParamName == VMP_O3) || (MeasuredParamName == VMP_H2S) || (MeasuredParamName == VMP_SO2)) && ((CalibStepNumber == DEVICE_API_CALIB_STATUS_STEP1) || (CalibStepNumber == DEVICE_API_CALIB_STATUS_STEP2)))
      {

        // These timers should not get reset.Anyways since we are blocking these APIs after encountering 2 Step gas, they won't get reset.
        // Put ON the timers for 2 Step Gases for Zero Air for the first step and also for the second step.
        StartTimersforTwoStepCaliGases();
      }

      Serial.println("Received the Measured Param, StepInfo and User Invoked Value.Starting sensor calculations.Making the hasSensorCalculationsBegun flag true.");
      hasSensorCalculationsBegun = true;
      BeginSensorCalibration(mapCalibrationInfo, mapCalibrationSensorValueInfo, mapConnectionInfo, mapDeviceInfo, MeasuredParamName, UserInputStep1Val, UserInputStep2Val, UserInputStep3Val, CalibStepNumber, Step1StatusInfo, Step2StatusInfo, Step3StatusInfo, PostCalCalibOutput);
    }
    else if (((CalibRetVal == STATUS_SUCCESS) && StatforInvokingfun) || ((CalibRetVal != STATUS_SUCCESS) && StatforInvokingfun))
    { //(&& Params are not present)

      // If the Params are empty, then start timer for 8 sec.
      objinvokeCalibStepInfoAgain.setDelay(INVOKE_CURRENT_CALIB_STEP);
      Serial.println("User has not entered anything.Firing getCurrentCalibStepInfo API again after 8 sec");
      // Make invokegetCalibStepInfoAgain Flag true, so that function will be executed after every 8 sec.
      invokegetCalibStepInfoAgain = true;
    }
    else if (CalibRetVal != STATUS_SUCCESS)
    {

      // If 'SUCCESS' is not received, print the error message.
      Serial.println("Could not receive 'SUCCESS' for getCalibrationStepInfo");
      Serial.println(CalibRetVal);
    }
  }

  // STEP '3':
  // Now if invokegetCalibStepInfoAgain is true execute getCalibrationStepInfo again and take further actions.
  if (invokegetCalibStepInfoAgain)
  {

    if (objinvokeCalibStepInfoAgain.isTimeOut())
    {

      // Set delay of 8 seconds again after Timeout.
      objinvokeCalibStepInfoAgain.setDelay(INVOKE_CURRENT_CALIB_STEP);

      Serial.println("8 Seconds are completed.Firing getCurrentCalibStepInfo API again.");

      CalibRetVal = getCalibrationStepInfo(mapConnectionInfo, mapDeviceInfo, StatforInvokingfun, MeasuredParamName, UserInputStep1Val, UserInputStep2Val, UserInputStep3Val, CalibStepNumber, Step1StatusInfo, Step2StatusInfo, Step3StatusInfo, PostCalCalibOutput);
      // Call a general sensor calculation function if you get SUCCESS for getCalibrationStepInfo along with the user inputs provided through the API.
      if ((CalibRetVal == STATUS_SUCCESS) && !StatforInvokingfun)
      { //(&& Params are present)
        // If we get 'SUCCESS' then only go further for Sensor Calibration.Else, if we get blank param or user didn't invoke then keep a window of 1 hr
        // and keep pinging every 8 sec.Suppose we get Param Name and Value, then pass those to the function below for sensor calculations.
        if (MeasuredParamName == VMP_NO2)
        {

          // These timers should not get reset.Anyways since we are blocking these APIs after encountering 2 Step gas, they won't get reset.
          StartTimersforTwoStepCaliGases();
        }
        else if (((MeasuredParamName == VMP_CO) || (MeasuredParamName == VMP_O3) || (MeasuredParamName == VMP_H2S) || (MeasuredParamName == VMP_SO2)) && ((CalibStepNumber == DEVICE_API_CALIB_STATUS_STEP1) || (CalibStepNumber == DEVICE_API_CALIB_STATUS_STEP2)))
        {

          // These timers should not get reset.Anyways since we are blocking these APIs after encountering 2 Step gas, they won't get reset.
          // Put ON the timers for 2 Step Gases for Zero Air for the first step and also for the second step.
          StartTimersforTwoStepCaliGases();
        }

        Serial.println("Received the Measured Param, StepInfo and User Invoked Value.Starting sensor calculations.Making the hasSensorCalculationsBegun flag true.");
        hasSensorCalculationsBegun = true;
        BeginSensorCalibration(mapCalibrationInfo, mapCalibrationSensorValueInfo, mapConnectionInfo, mapDeviceInfo, MeasuredParamName, UserInputStep1Val, UserInputStep2Val, UserInputStep3Val, CalibStepNumber, Step1StatusInfo, Step2StatusInfo, Step3StatusInfo, PostCalCalibOutput);
      }
      else if (CalibRetVal != STATUS_SUCCESS)
      {

        // If 'SUCCESS' is not received, print the error message.
        Serial.println("Could not receive 'SUCCESS' for getCalibrationStepInfo");
        Serial.println(CalibRetVal);
      }
      else
      {
        // Suppose we do not get Param Name and User invoked Value, then fire the getCurrentCalibStepInfo API again after 8 seconds.
        Serial.println("User has still not invoked anything after 8 seconds.Firing getCurrentCalibStepInfo API again after 8 seconds");
      }
    }
    else
    {

      Serial.println("Sorry...8 seconds has not been completed yet");
    }
  }
}

void StartTimersforTwoStepCaliGases()
{ 

  // if (MeasuredParamName == VMP_NO2)
  // {

  //   // Start the timers for NO2.
  //   objNO2StartCalibDelay.setDelay(NO2_CALIB_DELAY);
  //   objNO2WaitCalibDelay.setDelay(NO2_WAIT_CALIB_DELAY);
  //   objNO2ReadDelay.setDelay(NO2_READ_DELAY);
  //   Serial.println("The timers for NO2 have begun.");

  //   // Also, If the NO2 Calibration is triggered for Step2 then, start O3 Step2 calibration simultaneously.
  //   if (CalibStepNumber == DEVICE_API_CALIB_STATUS_STEP2)
  //   {
  //     Serial.println("O3 Timers started too along with NO2 for Step 2");
  //     // Start the timers for O3.Through the above condition we already know that it is in Step 2.
  //     objO3StartCalibDelay.setDelay(O3_CALIB_DELAY);
  //     objO3WaitCalibDelay.setDelay(O3_WAIT_CALIB_DELAY);
  //     objO3CaliReadDelay.setDelay(O3_READ_DELAY);
  //     Serial.println("The timers for O3 have begun.");
  //   }
  // }
  // else if (((MeasuredParamName == VMP_CO) || (MeasuredParamName == VMP_O3) || (MeasuredParamName == VMP_H2S) || (MeasuredParamName == VMP_SO2)) && (CalibStepNumber == DEVICE_API_CALIB_STATUS_STEP1))
  // {

  //   // The timers for all Zero Air gases have to be started simulatneously.If it is for step TWO, then this condition wont be statisfied, hence it will check for below else if conditions.
  //   objCOStartCalibDelay.setDelay(CO_CALIB_DELAY);
  //   objCOWaitCalibDelay.setDelay(CO_WAIT_CALIB_DELAY);
  //   objCOCaliReadDelay.setDelay(CO_READ_DELAY);
  //   Serial.println("The timers for CO have begun for Step ONE.");

  //   objO3StartCalibDelay.setDelay(O3_CALIB_DELAY);
  //   objO3WaitCalibDelay.setDelay(O3_WAIT_CALIB_DELAY);
  //   objO3CaliReadDelay.setDelay(O3_READ_DELAY);
  //   Serial.println("The timers for O3 have begun for Step ONE.");

  //   objH2SStartCalibDelay.setDelay(H2S_CALIB_DELAY);
  //   objH2SWaitCalibDelay.setDelay(H2S_WAIT_CALIB_DELAY);
  //   objH2SCaliReadDelay.setDelay(H2S_READ_DELAY);
  //   Serial.println("The timers for H2S have begun for Step ONE.");

  //   objSO2StartCalibDelay.setDelay(SO2_CALIB_DELAY);
  //   objSO2WaitCalibDelay.setDelay(SO2_WAIT_CALIB_DELAY);
  //   objSO2CaliReadDelay.setDelay(SO2_READ_DELAY);
  //   Serial.println("The timers for SO2 have begun for Step ONE.");
  // }
  // else if ((MeasuredParamName == VMP_CO) && (CalibStepNumber == DEVICE_API_CALIB_STATUS_STEP2))
  // {

  //   // Start the timers for CO.Through the above condition we already know that it is in Step 2.
  //   objCOStartCalibDelay.setDelay(CO_CALIB_DELAY);
  //   objCOWaitCalibDelay.setDelay(CO_WAIT_CALIB_DELAY);
  //   objCOCaliReadDelay.setDelay(CO_READ_DELAY);
  //   Serial.println("The timers for CO have begun for Step TWO.");
  // }
  // else if ((MeasuredParamName == VMP_O3) && (CalibStepNumber == DEVICE_API_CALIB_STATUS_STEP2))
  // {

  //   // Start the timers for O3.Through the above condition we already know that it is in Step 2.
  //   objO3StartCalibDelay.setDelay(O3_CALIB_DELAY);
  //   objO3WaitCalibDelay.setDelay(O3_WAIT_CALIB_DELAY);
  //   objO3CaliReadDelay.setDelay(O3_READ_DELAY);
  //   Serial.println("The timers for O3 have begun for Step TWO.");
  // }
  // else if ((MeasuredParamName == VMP_H2S) && (CalibStepNumber == DEVICE_API_CALIB_STATUS_STEP2))
  // {

  //   // Start the timers for H2S.Through the above condition we already know that it is in Step 2.
  //   objH2SStartCalibDelay.setDelay(H2S_CALIB_DELAY);
  //   objH2SWaitCalibDelay.setDelay(H2S_WAIT_CALIB_DELAY);
  //   objH2SCaliReadDelay.setDelay(H2S_READ_DELAY);
  //   Serial.println("The timers for H2S have begun for Step TWO.");
  // }
  // else if ((MeasuredParamName == VMP_SO2) && (CalibStepNumber == DEVICE_API_CALIB_STATUS_STEP2))
  // {

  //   // Start the timers for SO2.Through the above condition we already know that it is in Step 2.
  //   objSO2StartCalibDelay.setDelay(SO2_CALIB_DELAY);
  //   objSO2WaitCalibDelay.setDelay(SO2_WAIT_CALIB_DELAY);
  //   objSO2CaliReadDelay.setDelay(SO2_READ_DELAY);
  //   Serial.println("The timers for SO2 have begun for Step TWO.");
  // }
  // else
  // {

  //   Serial.println("Unknown MeasuredParamName for 2 Step Process. Unknown Param Type: " + MeasuredParamName);
  // }
}

void FireTimeoutforCalibration()
{

  // Now if the user has invoked any input and sensor calculations are going now then directly fire error JSON Body from that step itself.
  if (hasSensorCalculationsBegun && isDevcinCalibrationMode)
  {

    // Make the hasTimeOutOccuredduringSensorCal flag true indicating 1 hour is done now and also the sensor calculations are going on.
    hasTimeOutOccuredDuringSensorCal = true;
    // Also send the status of the TimeOut Flag through the function itself.
    Serial.println("hasSensorCalculationsBegun flag is still true meaning timeout has occured midway of sensor calculation.Firing Timeout API.");
    BeginSensorCalibration(mapCalibrationInfo, mapCalibrationSensorValueInfo, mapConnectionInfo, mapDeviceInfo, MeasuredParamName, UserInputStep1Val, UserInputStep2Val, UserInputStep3Val, CalibStepNumber, Step1StatusInfo, Step2StatusInfo, Step3StatusInfo, PostCalCalibOutput);
  }
  else if ((!hasSensorCalculationsBegun) && isDevcinCalibrationMode)
  {

    // Make the hasTimeOutOccuredAfterSensorCal flag true indicating 1 hour is done now and also the sensor calculation hasn't started yet.
    hasTimeOutOccuredAfterSensorCal = true;
    // Also send the status of the TimeOut Flag through the function itself.
    Serial.println("hasSensorCalculationsBegun flag is false meaning timeout has occured after sensor calculation.Firing Timeout API.");
    BeginSensorCalibration(mapCalibrationInfo, mapCalibrationSensorValueInfo, mapConnectionInfo, mapDeviceInfo, MeasuredParamName, UserInputStep1Val, UserInputStep2Val, UserInputStep3Val, CalibStepNumber, Step1StatusInfo, Step2StatusInfo, Step3StatusInfo, PostCalCalibOutput);
  }
  else
  {

    Serial.println("Timeout conditions are not met.The device might be out of calibration mode");
  }
}

void BluetoothIntial()
{
  // Advertize the device name for bluetooth with HHM suffix.
  String DeviceIDToAdvertizeForBT = "HHM_" + mapDeviceInfo[V_DEVICE_ID];
  bleString_t DeviceIDToAdvertizeForBTConversion = DeviceIDToAdvertizeForBT.c_str();

  // turn on the bluetooth.
  NimBLEDevice::init(DeviceIDToAdvertizeForBTConversion);

  // check if the bluetooth is turned on and is in the BLE_STATUS_ENABLED state.
  StateBle = checkIfBluetoothIsEnabled();

  if ((StateBle != "" || StateBle != NULL) & (StateBle == BLE_STATUS_ENABLED))
  {

    // if the bluetooth is turned on and is in the BLE_STATUS_ENABLED state the make this flag true.
    isBTEnabled = true;

    // create the ble server.
    pServer = NimBLEDevice::createServer();

    // create the ble service.
    NimBLEService *pService = pServer->createService(SERVICE_UUID);

    // define all the characteristics under that service.
    NimBLECharacteristic *pCharacteristicForAuthentication = pService->createCharacteristic(
        CharacteristicForAuthentication_UUID,
        NIMBLE_PROPERTY::READ |
            NIMBLE_PROPERTY::WRITE);

    NimBLECharacteristic *pCharacteristicToGetSSIDList = pService->createCharacteristic(
        CharacteristicToGetSSIDList_UUID,
        NIMBLE_PROPERTY::READ |
            NIMBLE_PROPERTY::WRITE);

    NimBLECharacteristic *pCharacteristicToGetDeviceInfo = pService->createCharacteristic(
        CharacteristicToGetDeviceInfo_UUID,
        NIMBLE_PROPERTY::READ |
            NIMBLE_PROPERTY::WRITE);

    NimBLECharacteristic *pCharacteristicToRestartDevice = pService->createCharacteristic(
        CharacteristicToRestartDevice_UUID,
        NIMBLE_PROPERTY::READ |
            NIMBLE_PROPERTY::WRITE |
            NIMBLE_PROPERTY::WRITE_NR);

    // initialize the advertising.
    pService->start();
    NimBLEAdvertising *pAdvertising = pServer->getAdvertising();

    // call all the callbacks for the characteristic.
    pCharacteristicForAuthentication->setCallbacks(new MyCallbacksForAuthentication());
    pCharacteristicToGetSSIDList->setCallbacks(new MyCallbacksToGetSSIDList());
    pCharacteristicToGetDeviceInfo->setCallbacks(new MyCallbacksToGetDeviceInfo());
    pCharacteristicToRestartDevice->setCallbacks(new MyCallbacksToRestartDevice());

    pServer->setCallbacks(new OnConnectAndDisconnectDevice());
  }
  else
  {
    isBTEnabled = false;
  }
}

void BluetoothDeinital()
{
  
  // if the wifi is connected then stop the bluetooth advertizing.

  // NimBLEAdvertising *pAdvertising = pServer->getAdvertising();
  // pAdvertising->stop();

  isBTEnabled = false;
  
  // Since the if device is initial continous there is issue of the memory lose.
  // We Deinitalise the BLE so the heap memory will on lose the memory.
  NimBLEDevice::deinit(true);

}
