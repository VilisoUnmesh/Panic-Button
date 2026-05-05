#include <ArduinoJson.h>
#include <HTTPClient.h>
#include <map>
#include "VDefines.h"
#include "VUtils.h"
#include "VAlertEngine.h"
#include "VInformationManager.h"
#include "VCommunication.h"

#include "VResponseParser.h"
#include "VDelay.h"
#include "VCalculation.h"
#include "VSensors.h"



DELAY   objAlertDelay_HUM;
DELAY   objAlertDelay_LPG;
DELAY   objAlertDelay_TEMP;

extern SENSOR_DATA SensorValue;

ALERT_DELAY_COUNTER objAlertCounter;

String retAlertTime;
String strAlertPostBody = "";

// Flag to avaoid mix-up of alerts data with the backlog.
extern bool isAverageSensorValuesCalcualted;

void alert_initAlertSystem () {
  
  sensor_initAlertBuffers();

  objAlertDelay_HUM.setDelay(ALERT_DELAY_HUM);
  objAlertDelay_LPG.setDelay(ALERT_DELAY_LPG);
  objAlertDelay_TEMP.setDelay(ALERT_DELAY_TEMP);
}

String getParNameBasedOnType (String inParamNameType) {

  if(inParamNameType == VMP_HUM) {
    return "Humidity";
  } else if(inParamNameType == VMP_TEMP) {
    return "Temperature";
  } else if(inParamNameType == VMP_LPG) {
    return "LPG";
  } else {
    Serial.println("Unable to get ParamName. Unknown Param Type: " + inParamNameType);
    return ""; // Return empty tag
  }
}

String getUnitsBasedOnParamtype( String inParamNameType) {
  if(inParamNameType == VMP_NO2 || inParamNameType == VMP_O3 || inParamNameType == VMP_H2S || inParamNameType == VMP_SO2 || inParamNameType == VMP_VOC) {
    return "PPB";
  } else if(inParamNameType == VMP_CO || inParamNameType == VMP_NH3 ||inParamNameType == VMP_NH3OD || inParamNameType == VMP_CO2 || inParamNameType == VMP_CH4) {
    return "PPM";
  } else if(inParamNameType == VMP_HUM) {
    return "Percent";
  } else if(inParamNameType == VMP_PM1 || inParamNameType == VMP_PM10 || inParamNameType == VMP_PM25) {
    return "micro-gm/cubic-mtr";
  } else if(inParamNameType == VMP_TEMP) {
    return "Degree Celcius";
  } else if(inParamNameType == VMP_AQI || inParamNameType == VMP_CAQI){
    return "";
  } else {
    Serial.println("Unable to get Units. Unknown Param Type: " + inParamNameType);
    return ""; // Return empty tag
  }
}


void setDelayBasedOnType (String inParamNameType) {

  if(inParamNameType.equals(VMP_HUM)) {
    objAlertDelay_HUM.setDelay(ALERT_DELAY_HUM);

  } else if(inParamNameType.equals(VMP_LPG)) {
    objAlertDelay_LPG.setDelay(ALERT_DELAY_LPG);

  } else if(inParamNameType.equals(VMP_TEMP)) {
    objAlertDelay_TEMP.setDelay(ALERT_DELAY_TEMP);

  }else {
    Serial.print("Unable to set. Unknown Param Type: ");
    Serial.println(inParamNameType);   
  } 
}

bool ifDelayExpired(String inParamNameType) {

 if(inParamNameType.equals(VMP_HUM)) {
 //   Serial.print("Remaining Timout(S) of HUM: "); 
 //   Serial.println(objAlertDelay_HUM.getRemDelayinMS()/1000); 
    return objAlertDelay_HUM.isTimeOut();

  } else if(inParamNameType.equals(VMP_LPG)) {
    return objAlertDelay_LPG.isTimeOut();

  } else if(inParamNameType.equals(VMP_TEMP)) {
 //   Serial.print("Remaining Timout(S) of TEMP: "); 
 //   Serial.println(objAlertDelay_TEMP.getRemDelayinMS()/1000); 
    return objAlertDelay_TEMP.isTimeOut();
  } else
  {
    Serial.println("Unknown Param Type: " + inParamNameType); 
    return 0;
  }  
}


String getAlertSettingsFromServer(std::map<String, String>& inMapConnectionInfo, 
                                  std::map<String, String>& inMapDeviceInfo,
                                  std::map<String, CVSingleAlertSetting>& inMapAlertSettings){

  String lstrRetVal = STATUS_SUCCESS;

  if( inMapDeviceInfo.size() <= 0 || inMapConnectionInfo.size() <= 0 ||
      inMapConnectionInfo.find(DEVC_API_URL) == inMapConnectionInfo.end() ||
      inMapDeviceInfo.find(V_DEVICE_ID) == inMapDeviceInfo.end() ||
      inMapDeviceInfo.find(V_DEVICE_AUTH) == inMapDeviceInfo.end() ) {

    Serial.println("Required Keys are missing from the DeviceInfo/Connection Map.");

    lstrRetVal = REQUIRED_KEYS_MISSING_IN_MAP; // Required Keys are missing from the DeviceInfo/Connection Map.
    return lstrRetVal;
  }

  // Request for getting Alert Settings
  HTTPClient http;

  String lstrMessage = "";
  DeserializationError err;

  String strPostBody =  String("{") +
                          "\"DeviceID\": \"" + inMapDeviceInfo[V_DEVICE_ID] + "\"," +
                          "\"DeviceAuth\": \"" + inMapDeviceInfo[V_DEVICE_AUTH] + "\""
                        "}";


  http.begin( inMapConnectionInfo[DEVC_API_URL] + "vdevice/getAlertSettings/");  // Specify destination for HTTP request
  http.addHeader("Content-Type", "application/json"); // Specify content-type header

  #ifdef TYPE
    Serial.println("Sending Reqest for Alert Config");
    Serial.println(strPostBody);
  #endif
  
  int httpResponseCode = http.POST(strPostBody); // Send the actual POST request

  if( httpResponseCode > 0 ) {
    if(httpResponseCode == HTTP_CODE_OK) {

      String response = http.getString(); // Get the response to the request

      Serial.println("Response from Server:");
      Serial.println(response);

      JsonObject objResponseJson;
      String strAlertSettingsJson;      
      DynamicJsonDocument docResponseJson(2048);
      err = deserializeJson(docResponseJson, response);
      if (err) {
        Serial.print("Error while converting Http Response JSON String to JSON Document");
        Serial.println(err.c_str());
      } else {
        objResponseJson = docResponseJson.as<JsonObject>();  

        if( objResponseJson.containsKey(DEVICE_API_RESPONSE_CODE) &&
            objResponseJson[DEVICE_API_RESPONSE_CODE].as<String>().equals(DEVICE_API_RESPONSE_SUCCESS_CODE) &&
            objResponseJson.containsKey("AlertSettings") ) {

          // Get required information from JSON Object
          strAlertSettingsJson = objResponseJson["AlertSettings"].as<String>();

          JsonObject objAlertSettingsJson;
          DynamicJsonDocument doc2(2048);
          err = deserializeJson(doc2, strAlertSettingsJson);
          if (err) {
            Serial.print("Error while converting AlertSettingJSON String to JSON Document. Error: ");
            Serial.println(err.c_str());
          } else {
            objAlertSettingsJson = doc2.as<JsonObject>();
          }
        
          DynamicJsonDocument docSingleAlertSetting(2048);
          JsonObject objJsonSingleAlertSetting;
          
          for (JsonPair p : objAlertSettingsJson) {
            String strMeasuredParam = String( p.key().c_str() );
            String strSingleParamAlertSetting = p.value().as<String>();

            // Serial.print("String of Alert repsonse: ");
            // Serial.println(strSingleParamAlertSetting);

            CVSingleAlertSetting lobjSingleAlertSetting;

            if( lobjSingleAlertSetting.initializeObjectFromJsonString(strSingleParamAlertSetting) ) {
              // Fill the alert setting in global map to be used later
              inMapAlertSettings[strMeasuredParam] = lobjSingleAlertSetting;
            } else {
              Serial.println( "Should not happen. Error while converting Json String for Measured Param [" + 
                strMeasuredParam + "] to Alert Settings object." );
              continue; // Skip this alert setting              
            }

          }

        } else {
          if( objResponseJson.containsKey(DEVICE_API_RESPONSE_FAILURE_MESSAGE) ) {
            lstrMessage = objResponseJson[DEVICE_API_RESPONSE_FAILURE_MESSAGE].as<String>();
          } else {
            lstrMessage = "Should not happen. Http Get Alert Settings failed.";
          }
          Serial.println(lstrMessage);

          lstrRetVal = objResponseJson.containsKey(DEVICE_API_RESPONSE_CODE) ?
                      objResponseJson[DEVICE_API_RESPONSE_CODE].as<String>() : DEVICE_API_RESPONSE_UNKNOWN_STATUS;
                      
        }

      }
  
    } else {
      lstrRetVal = DEVICE_API_RESPONSE_HTTP_NOT_OK;
      Serial.printf("\nHTTP Post failed while getting Alert Settings. Result Not HTTP_CODE_OK.");
    }

  } else {
    lstrRetVal = DEVICE_API_RESPONSE_HTTP_REQUEST_FAILED;   
    Serial.printf("\nHTTP Post failed while getting Alert Settings. Error: %s", http.errorToString(httpResponseCode).c_str());
  }

  http.end();  // Free resources

  return lstrRetVal;
}


// String alert_handleAllActiveAlerts(std::map<String, String>& inMapConnectionInfo,
//                          std::map<String, String>& inMapDeviceInfo,
//                          std::map<String, CVSingleAlertSetting>& inMapAlertSettings,
//                          std::map<String, double>& inMapSensorReadings,
//                          String AlertTime,
//                          String &retAlertTime,
//                          String RTCStat ){

//   String lstrResult = NO_ALERT;

//   retAlertTime = AlertTime;

//   String lstrParam;
//   bool isAlarmSet;

//   float triggerValue = 0.0;
//   struct alarm_settings a_config;
  
//   int32_t retStatus = -1;
//   int32_t retFromParser = -1;

//   uint32_t writeIndex = 0;

//   // Don't keep it inside for loop as every time during each iteration map will be cleared and we will loose all trigger values of 'previous iteration' too.
//   if(isAverageSensorValuesCalcualted) {  
              
//     // This function is called because the mapDeviceValues map is used for sending both backlog as well as current data.
//     // The data sent after Alerts will have mix of both 'Trigger' and old backlog data in case any backlog is sent just prior to alerts.
//     // Hence we are clearing the mapDeviceValues map using the below function and reinserting the recently calculated averaged out values along
//     // with the 'Trigger' value too. At start, no average will be present so on reboot just insert the trigger values, otherwise if there is only 'key' and no 'value', then the UI will show as value '0' which is wrong.
//     sensor_reinsertAveragedOutValues(inMapSensorReadings);

//   } else if(!isAverageSensorValuesCalcualted) {

//     // Since its first Alert after reboot, we need to clear the mapDeviceValues map and insert only the 'Trigger values' as the 
//     // mapDeviceValues map may be containing old backlog data and also Average has not been calculated yet.
//     inMapSensorReadings.clear();
//   }

//   //Create an iterator for Map-AlertSettings
//   std::map<String, CVSingleAlertSetting>::iterator row;

//   //Check all Alerts one by one
//   for(row=inMapAlertSettings.begin(); row!=inMapAlertSettings.end(); row++){

//     triggerValue = 0.0;
//     lstrParam = row->first;
//     isAlarmSet = row->second.canNotify();

//     if(!isAlarmSet){
//       //If Alert-Notify is not set, move to next Alert
//       continue;
//     }

//     a_config.lowCutoff = row->second.getLow();
//     a_config.highCutoff = row->second.getHigh();

//     a_config.isLowNull = row->second.isLowNull();
//     a_config.isHighNull = row->second.isHighNull();

//     String lstrLowerSetting = (a_config.isLowNull) ? "null" : String(a_config.lowCutoff, 2); 
//     String lstrHigherSetting = (a_config.isHighNull) ? "null" : String(a_config.highCutoff, 2); 
    
//     String lstrAlertMsg;

//     // If Time-out period of that item is expired
//     if(ifDelayExpired(lstrParam)){

//       // Print the Parameter, including settings
//       Serial.println();
//       Serial.println(lstrParam+":"+isAlarmSet+", "+a_config.lowCutoff +":"+a_config.isLowNull +", " +
//                                                   a_config.highCutoff+":" + a_config.isHighNull);

//       // Set the Delay again for that particular item
//       setDelayBasedOnType(lstrParam);

//       // Get both Write Index and Read Index
//       writeIndex = sensor_getWriteIndexBasedOnType(lstrParam);

//       try{
//         // Read the current data of that particular item
//         retStatus = calculation_detectValidTriggerPoint(sensor_getBufferBasedOnType(lstrParam),
//                                                         ALERT_BUFFER_SIZE,
//                                                         writeIndex, sensor_getReadIndexBasedOnType(lstrParam), 
//                                                         &a_config, triggerValue);
//       }
//       catch(...){
//       Serial.println("calculation_detectValidTriggerPoint: Error occured"); 
//       }
      
//       Serial.print("Ret Stat: "); 
//       Serial.println(retStatus);
//       Serial.print("Trigger Val: "); 
//       Serial.println(triggerValue);

//       // Convert the trigger point value into string                                                
//       String lstrParamValue = String(triggerValue);
      
//       if(retStatus == VALID_POSITIVE_TRIGGER){
//         // If it hits the higher cut-off
//         lstrAlertMsg = getParNameBasedOnType(lstrParam) + " value " + lstrParamValue + " has gone above " + lstrHigherSetting + 
//                             " " +getUnitsBasedOnParamtype(lstrParam) + ".";;

//       } else if(retStatus == VALID_NEGATIVE_TRIGGER){
//         // If it hits lower cut-off
//         lstrAlertMsg = getParNameBasedOnType(lstrParam) + " value " + lstrParamValue + " has gone below " + lstrLowerSetting + 
//                             " " + getUnitsBasedOnParamtype(lstrParam) + ".";

//       }

//       if(lstrParam == VMP_LPG) {
        
//         if(retStatus == VALID_NEGATIVE_TRIGGER) {

//           // If it hits the lower cut-off
//           lstrAlertMsg = "LPG/LNG Leak Detected";

//         }
//       }

//       String relURI = "vdevice/sendAlertMessage/";
//       String httpResposne;

//       if(RTCStat == RTC_DATE_TIME_INVALID) {

//         strAlertPostBody =  String("{") +
//                                   "\"DeviceID\": \"" + inMapDeviceInfo[V_DEVICE_ID] + "\", " +
//                                   "\"DeviceAuth\": \"" + inMapDeviceInfo[V_DEVICE_AUTH] + "\", " +
//                                   "\"MeasuredParam\": \"" + lstrParam + "\", " +
//                                   "\"Value\": \"" + lstrParamValue + "\", " +
//                                   "\"MinLimitVal\": \""+ lstrLowerSetting + "\"," +
//                                   "\"MaxLimitVal\": \""+ lstrHigherSetting + "\"," +
//                                   "\"AlertMessage\": \"" + lstrAlertMsg + "\", " +
//                                   "\"AlertTime\": null " +
//                                   "}";
//       } else {

//         strAlertPostBody =  String("{") +
//                                   "\"DeviceID\": \"" + inMapDeviceInfo[V_DEVICE_ID] + "\", " +
//                                   "\"DeviceAuth\": \"" + inMapDeviceInfo[V_DEVICE_AUTH] + "\", " +
//                                   "\"MeasuredParam\": \"" + lstrParam + "\", " +
//                                   "\"Value\": \"" + lstrParamValue + "\", " +
//                                   "\"MinLimitVal\": \""+ lstrLowerSetting + "\"," +
//                                   "\"MaxLimitVal\": \""+ lstrHigherSetting + "\"," +
//                                   "\"AlertMessage\": \"" + lstrAlertMsg + "\", " +
//                                   "\"AlertTime\": \"" + AlertTime + "\" " +
//                                   "}"; 

//       }
                                  
//       if((retStatus == VALID_POSITIVE_TRIGGER) ||
//           (retStatus == VALID_NEGATIVE_TRIGGER)) {
        
//         // The data sent after alert will have the same value as that of alert triggered for that lstrparam.
//         inMapSensorReadings[lstrParam] = triggerValue;    

//         // Once the alert is triggered immediately send the next alert after 15 min or 30 sec
//         // according to the parameter. 
//         objAlertCounter.setCounterforTrigger(lstrParam);

//         Serial.println("Sending Alert to Server");

//         if(comm_communicateToServer(inMapConnectionInfo, inMapDeviceInfo, relURI, strAlertPostBody, httpResposne)){
          
//           Serial.println("Server Response");       
//           retFromParser = parseAlertResponse(lstrParam, httpResposne, inMapAlertSettings);

//           if(retFromParser != UNKNOWN){
//             lstrResult = STATUS_SUCCESS;
//           }
          
//         } else {
//           lstrResult = DEVICE_API_RESPONSE_HTTP_REQUEST_FAILED;
//         }
        
//       } else {
//         Serial.println("Alert Engine: No Valid Trigger Point");
//         Serial.println();
//         // If there is no trigger then the counter will be zero, and the alert check will continue every 5 sec 
//         // or 10 sec according to the parameter.
//         objAlertCounter.ResetCounterforNoTrigger(lstrParam);
//       }
//     } 
//     else 
//     {
//       Serial.println("TIMEOUT For the Parameter is not yet Done.");
//     }

//   }
  
//   return lstrResult;
// }

String alert_handleAllActiveAlerts(std::map<String, String>& inMapConnectionInfo,
                         std::map<String, String>& inMapDeviceInfo,
                         std::map<String, CVSingleAlertSetting>& inMapAlertSettings,
                         std::map<String, double>& inMapSensorReadings,
                         std::map<String, CVDeviceModelSingleSensorInfo>& inMapDeviceModelSensorInfo,
                         String AlertTime,
                         String &retAlertTime,
                         String RTCStat ){

  String lstrResult = NO_ALERT;

  retAlertTime = AlertTime;

  String lstrParam;
  bool isAlarmSet;

  String lstrParamforModel;
  bool isEmergencyAlert;

  float triggerValue = 0.0;
  struct alarm_settings a_config;
  
  int32_t retStatus = -1;
  int32_t retFromParser = -1;

  uint32_t writeIndex = 0;

  // Don't keep it inside for loop as every time during each iteration map will be cleared and we will loose all trigger values of 'previous iteration' too.
  if(isAverageSensorValuesCalcualted) {  
              
    // This function is called because the mapDeviceValues map is used for sending both backlog as well as current data.
    // The data sent after Alerts will have mix of both 'Trigger' and old backlog data in case any backlog is sent just prior to alerts.
    // Hence we are clearing the mapDeviceValues map using the below function and reinserting the recently calculated averaged out values along
    // with the 'Trigger' value too. At start, no average will be present so on reboot just insert the trigger values, otherwise if there is only 'key' and no 'value', then the UI will show as value '0' which is wrong.
    sensor_reinsertAveragedOutValues(inMapSensorReadings);

  } else if(!isAverageSensorValuesCalcualted) {

    // Since its first Alert after reboot, we need to clear the mapDeviceValues map and insert only the 'Trigger values' as the 
    // mapDeviceValues map may be containing old backlog data and also Average has not been calculated yet.
    inMapSensorReadings.clear();
  }

  Serial.println("===================================================================================================================");

  //Create an iterator for Map-AlertSettings
  std::map<String, CVSingleAlertSetting>::iterator row;

  //Check all Alerts one by one
  for(row=inMapAlertSettings.begin(); row!=inMapAlertSettings.end(); row++){

    triggerValue = 0.0;
    lstrParam = row->first;
    isAlarmSet = row->second.canNotify();

    // Check for the Emergency Alert Setting in the Model for the Each Parameter
    auto it = inMapDeviceModelSensorInfo.find(lstrParam);

    if (it != inMapDeviceModelSensorInfo.end()) {
        
        lstrParamforModel = it->first;
        isEmergencyAlert = it->second.getEmergencyAlert(); 
    }

    if(!isAlarmSet){
      //If Alert-Notify is not set, move to next Alert
      continue;
    }

    Serial.println();
    Serial.println("EmergencyAlert " +lstrParamforModel+":"+isEmergencyAlert);

    a_config.lowCutoff = row->second.getLow();
    a_config.highCutoff = row->second.getHigh();

    a_config.isLowNull = row->second.isLowNull();
    a_config.isHighNull = row->second.isHighNull();

    String lstrLowerSetting = (a_config.isLowNull) ? "null" : String(a_config.lowCutoff, 2); 
    String lstrHigherSetting = (a_config.isHighNull) ? "null" : String(a_config.highCutoff, 2); 
    
    String lstrAlertMsg = "null";
    String lstrAlertType = "null";

    // if(objAlertCounter.getAlertFlag(lstrParam))
    // {
    //   Serial.println("The Flag is High");
    // }

    // If Time-out period of that item is expired
    if(ifDelayExpired(lstrParam) || objAlertCounter.getAlertFlag(lstrParam)){

      bool DelayExpired = ifDelayExpired(lstrParam);
      bool AlertFlag = objAlertCounter.getAlertFlag(lstrParam);

      // Print the Parameter, including settings
      Serial.println();
      Serial.println(lstrParam+":"+isAlarmSet+", "+a_config.lowCutoff +":"+a_config.isLowNull +", " +
                                                  a_config.highCutoff+":" + a_config.isHighNull);

      // Set the Delay again for that particular item
      if(DelayExpired)
      {
        setDelayBasedOnType(lstrParam);
      }
      
      // Get both Write Index and Read Index
      writeIndex = sensor_getWriteIndexBasedOnType(lstrParam);

      try{
        // Read the current data of that particular item
        retStatus = calculation_detectValidTriggerPoint(sensor_getBufferBasedOnType(lstrParam),
                                                        ALERT_BUFFER_SIZE,
                                                        writeIndex, sensor_getReadIndexBasedOnType(lstrParam), 
                                                        &a_config, triggerValue);
      }
      catch(...){
        Serial.println("calculation_detectValidTriggerPoint: Error occured"); 
      }
      
      Serial.print("Ret Stat: "); 
      Serial.println(retStatus);
      Serial.print("Trigger Val: "); 
      Serial.println(triggerValue);

      // Convert the trigger point value into string                                                
      String lstrParamValue = String(triggerValue);
      
      if(retStatus == VALID_POSITIVE_TRIGGER){
        // If it hits the higher cut-off
        lstrAlertMsg = getParNameBasedOnType(lstrParam) + " value " + lstrParamValue + " has gone above " + lstrHigherSetting + 
                            " " +getUnitsBasedOnParamtype(lstrParam) + ".";
        
        if(isEmergencyAlert)
        {
          //If Emergency-Notify is not set, move to next Alert
          if(triggerValue > a_config.highCutoff)
          {
            lstrAlertType = "EMERGENCY_ALERT";
          }
          else
          {
            lstrAlertType = "WARNING_ALERT";
          }
          objAlertCounter.setAlertFlagHIGH(lstrParam);
        }

      } else if(retStatus == VALID_NEGATIVE_TRIGGER){
        // If it hits lower cut-off
        lstrAlertMsg = getParNameBasedOnType(lstrParam) + " value " + lstrParamValue + " has gone below " + lstrLowerSetting + 
                            " " + getUnitsBasedOnParamtype(lstrParam) + ".";

        if(isEmergencyAlert)
        {
          //If Emergency-Notify is not set, move to next Alert
          if(triggerValue < a_config.lowCutoff)
          {
            lstrAlertType = "EMERGENCY_ALERT";
          }
          else
          {
            lstrAlertType = "WARNING_ALERT";
          }
          objAlertCounter.setAlertFlagHIGH(lstrParam);
        }

      }

      if(lstrParam == VMP_LPG) {
        
        if(retStatus == VALID_POSITIVE_TRIGGER) {
          // If it hits the lower cut-off
          lstrAlertMsg = "LPG/LNG Leak Detected";

        }
      }

      if(retStatus == NO_VALID_TRIGGER)
      {
        if(isEmergencyAlert)
        {
          lstrAlertMsg = "No Detection";
          lstrAlertType = "NO_ALERT";
          if(objAlertCounter.getAlertFlag(lstrParam))
          {
            lstrAlertType = "STOP_ALERT";
            lstrParamValue = lstrHigherSetting;
          }
        }
      }

      String relURI = "vdevice/sendAlertMessage/";
      String httpResposne;

      strAlertPostBody = "";

      // Create a StaticJsonDocument with a suitable capacity
      StaticJsonDocument<512> jsonDocforAlert;

      if(RTCStat == RTC_DATE_TIME_INVALID) {

        //Json String Format

        if(isEmergencyAlert)
        {
          jsonDocforAlert[V_DEVICE_ID] = inMapDeviceInfo[V_DEVICE_ID];
          jsonDocforAlert[V_DEVICE_AUTH] = inMapDeviceInfo[V_DEVICE_AUTH];
          jsonDocforAlert[V_MEASURED_PARAM] = lstrParam;
          jsonDocforAlert[V_VALUE] = lstrParamValue;
          jsonDocforAlert[V_MIN_LIMIT_VAL] = lstrLowerSetting;
          jsonDocforAlert[V_MAX_LIMIT_VAL] = lstrHigherSetting;
          jsonDocforAlert[V_ALERT_MESS] = lstrAlertMsg;
          jsonDocforAlert[V_ALERT_TYPE] = lstrAlertType;
          jsonDocforAlert[V_ALERT_TIME] = NULL;
        }
        else
        {
          jsonDocforAlert[V_DEVICE_ID] = inMapDeviceInfo[V_DEVICE_ID];
          jsonDocforAlert[V_DEVICE_AUTH] = inMapDeviceInfo[V_DEVICE_AUTH];
          jsonDocforAlert[V_MEASURED_PARAM] = lstrParam;
          jsonDocforAlert[V_VALUE] = lstrParamValue;
          jsonDocforAlert[V_MIN_LIMIT_VAL] = lstrLowerSetting;
          jsonDocforAlert[V_MAX_LIMIT_VAL] = lstrHigherSetting;
          jsonDocforAlert[V_ALERT_MESS] = lstrAlertMsg;
          jsonDocforAlert[V_ALERT_TIME] = NULL;
        }

        // strAlertPostBody =  String("{") +
        //                           "\"DeviceID\": \"" + inMapDeviceInfo[V_DEVICE_ID] + "\", " +
        //                           "\"DeviceAuth\": \"" + inMapDeviceInfo[V_DEVICE_AUTH] + "\", " +
        //                           "\"MeasuredParam\": \"" + lstrParam + "\", " +
        //                           "\"Value\": \"" + lstrParamValue + "\", " +
        //                           "\"MinLimitVal\": \""+ lstrLowerSetting + "\"," +
        //                           "\"MaxLimitVal\": \""+ lstrHigherSetting + "\"," +
        //                           "\"AlertMessage\": \"" + lstrAlertMsg + "\", " +
        //                           "\"AlertTime\": null " +
        //                           "}";
      } else {

        if(isEmergencyAlert)
        {
          jsonDocforAlert[V_DEVICE_ID] = inMapDeviceInfo[V_DEVICE_ID];
          jsonDocforAlert[V_DEVICE_AUTH] = inMapDeviceInfo[V_DEVICE_AUTH];
          jsonDocforAlert[V_MEASURED_PARAM] = lstrParam;
          jsonDocforAlert[V_VALUE] = lstrParamValue;
          jsonDocforAlert[V_MIN_LIMIT_VAL] = lstrLowerSetting;
          jsonDocforAlert[V_MAX_LIMIT_VAL] = lstrHigherSetting;
          jsonDocforAlert[V_ALERT_MESS] = lstrAlertMsg;
          jsonDocforAlert[V_ALERT_TYPE] = lstrAlertType;
          jsonDocforAlert[V_ALERT_TIME] = AlertTime;
        }
        else
        {
          jsonDocforAlert[V_DEVICE_ID] = inMapDeviceInfo[V_DEVICE_ID];
          jsonDocforAlert[V_DEVICE_AUTH] = inMapDeviceInfo[V_DEVICE_AUTH];
          jsonDocforAlert[V_MEASURED_PARAM] = lstrParam;
          jsonDocforAlert[V_VALUE] = lstrParamValue;
          jsonDocforAlert[V_MIN_LIMIT_VAL] = lstrLowerSetting;
          jsonDocforAlert[V_MAX_LIMIT_VAL] = lstrHigherSetting;
          jsonDocforAlert[V_ALERT_MESS] = lstrAlertMsg;
          jsonDocforAlert[V_ALERT_TIME] = AlertTime;
        }

        // strAlertPostBody =  String("{") +
        //                           "\"DeviceID\": \"" + inMapDeviceInfo[V_DEVICE_ID] + "\", " +
        //                           "\"DeviceAuth\": \"" + inMapDeviceInfo[V_DEVICE_AUTH] + "\", " +
        //                           "\"MeasuredParam\": \"" + lstrParam + "\", " +
        //                           "\"Value\": \"" + lstrParamValue + "\", " +
        //                           "\"MinLimitVal\": \""+ lstrLowerSetting + "\"," +
        //                           "\"MaxLimitVal\": \""+ lstrHigherSetting + "\"," +
        //                           "\"AlertMessage\": \"" + lstrAlertMsg + "\", " +
        //                           "\"AlertTime\": \"" + AlertTime + "\" " +
        //                           "}"; 

      }

      // Serialize JSON to a string
      serializeJson(jsonDocforAlert, strAlertPostBody);

      // Validate JSON by deserializing it back
      StaticJsonDocument<512> validationDoc;
      DeserializationError error = deserializeJson(validationDoc, strAlertPostBody);

      if (error) {
          Serial.println("Error in JSON creation/validation:");
          Serial.println(error.c_str());
          return "";  // Return an empty string on error
      }

      Serial.println("JSON Created and Validated Successfully:");
      Serial.println(strAlertPostBody);

      if(((retStatus == VALID_POSITIVE_TRIGGER) && DelayExpired) ||
          ((retStatus == VALID_NEGATIVE_TRIGGER) && DelayExpired) ||
          (retStatus == NO_VALID_TRIGGER && AlertFlag)) {
                                  
      // if((retStatus == VALID_POSITIVE_TRIGGER) ||
      //     (retStatus == VALID_NEGATIVE_TRIGGER) ) {
        
        // The data sent after alert will have the same value as that of alert triggered for that lstrparam.
        inMapSensorReadings[lstrParam] = triggerValue;    

        // Once the alert is triggered immediately send the next alert after 15 min or 30 sec
        // according to the parameter. 
        objAlertCounter.setCounterforTrigger(lstrParam);

        Serial.println("Sending Alert to Server");

        if(comm_communicateToServer(inMapConnectionInfo, inMapDeviceInfo, relURI, strAlertPostBody, httpResposne)){
          
          Serial.println("Server Response");       
          retFromParser = parseAlertResponse(lstrParam, httpResposne, inMapAlertSettings);

          if(retFromParser != UNKNOWN){
            lstrResult = STATUS_SUCCESS;
            if(retStatus == NO_VALID_TRIGGER && AlertFlag)
            {
              Serial.println("Setting the Alert Flag LOW");
              objAlertCounter.setAlertFlagLOW(lstrParam);
              //If the the Alert for the stop is send reset the counter as the alert is not no more
              objAlertCounter.ResetCounterforNoTrigger(lstrParam);
            }
          }
          
        } else {
          lstrResult = DEVICE_API_RESPONSE_HTTP_REQUEST_FAILED;
        }
        
      }
      else if(((retStatus == VALID_POSITIVE_TRIGGER) && !DelayExpired) ||
            ((retStatus == VALID_NEGATIVE_TRIGGER) && !DelayExpired))
      {
        Serial.println("Alert Engine: Trigger Point, Skip the Step");
        Serial.println();
      }
      else {
        Serial.println("Alert Engine: No Valid Trigger Point");
        Serial.println();
        // If there is no trigger then the counter will be zero, and the alert check will continue every 5 sec 
        // or 10 sec according to the parameter.
        objAlertCounter.ResetCounterforNoTrigger(lstrParam);
      }
    } 
    else 
    {
      Serial.println("TIMEOUT For the Parameter is not yet Done.");
    }

  }
  
  return lstrResult;
}

String alert_handleAllActiveAlerts_for_Panic(std::map<String, String>& inMapConnectionInfo,
                         std::map<String, String>& inMapDeviceInfo,
                         std::map<String, CVSingleAlertSetting>& inMapAlertSettings,
                         std::map<String, CVDeviceModelSingleSensorInfo>& inMapDeviceModelSensorInfo,
                         bool inIsPanicButtonPressed){

  String lstrResult = NO_ALERT;

  // retAlertTime = AlertTime;

  String lstrParam = "LPG";
  bool isAlarmSet;

  int lstrParamValue;

  String lstrAlertType = "EMERGENCY_ALERT";

  String lstrAlertMsg;

  lstrAlertMsg = "PANIC BUTTON PRESSED";

  String lstrParamforModel;
  bool isEmergencyAlert;

  float triggerValue = 0.0;
  struct alarm_settings a_config;
  
  int32_t retStatus = -1;
  int32_t retFromParser = -1;

  uint32_t writeIndex = 0;

      String relURI = "vdevice/sendAlertMessage/";
      String httpResposne;

      strAlertPostBody = "";

      // Create a StaticJsonDocument with a suitable capacity
      StaticJsonDocument<512> jsonDocforAlert;

      isEmergencyAlert = true;

      String lstrLowerSetting = "null"; 
      String lstrHigherSetting = "2.5";

      if(inIsPanicButtonPressed)
      {
        lstrAlertType = "EMERGENCY_ALERT";
        lstrAlertMsg = "PANIC BUTTON PRESSED";
        lstrParamValue = 10;
      }
      else
      {
        lstrAlertType = "STOP_ALERT";
        lstrAlertMsg = "PANIC BUTTON RELEASED";
        lstrParamValue = 1;
      }

      strAlertPostBody =  String("{") +
                                  "\"DeviceID\": \"" + inMapDeviceInfo[V_DEVICE_ID] + "\", " +
                                  "\"DeviceAuth\": \"" + inMapDeviceInfo[V_DEVICE_AUTH] + "\", " +
                                  "\"MeasuredParam\": \"" + lstrParam + "\", " +
                                  "\"Value\": " + lstrParamValue + ", " +
                                  "\"MinLimitVal\": " + lstrLowerSetting + "," +
                                  "\"MaxLimitVal\": "+ lstrHigherSetting + "," +
                                  "\"AlertMessage\": \"" + lstrAlertMsg + "\", " +
                                  "\"AlertType\": \"" + lstrAlertType + "\", " +
                                  "\"AlertTime\": 0" +
                                  "}";

      //Json String Format

      // if(isEmergencyAlert)
      // {
      //   jsonDocforAlert[V_DEVICE_ID] = inMapDeviceInfo[V_DEVICE_ID];
      //   jsonDocforAlert[V_DEVICE_AUTH] = inMapDeviceInfo[V_DEVICE_AUTH];
      //   jsonDocforAlert[V_MEASURED_PARAM] = lstrParam;
      //   jsonDocforAlert[V_VALUE] = lstrParamValue; // Panic Value
      //   jsonDocforAlert[V_MIN_LIMIT_VAL] = "null";
      //   jsonDocforAlert[V_MAX_LIMIT_VAL] = 2.5;
      //   jsonDocforAlert[V_ALERT_MESS] = lstrAlertMsg;
      //   jsonDocforAlert[V_ALERT_TYPE] = lstrAlertType;
      //   jsonDocforAlert[V_ALERT_TIME] = "null";
      // }
      // else
      // {
      //   jsonDocforAlert[V_DEVICE_ID] = inMapDeviceInfo[V_DEVICE_ID];
      //   jsonDocforAlert[V_DEVICE_AUTH] = inMapDeviceInfo[V_DEVICE_AUTH];
      //   jsonDocforAlert[V_MEASURED_PARAM] = lstrParam;
      //   jsonDocforAlert[V_VALUE] = lstrParamValue;
      //   jsonDocforAlert[V_MIN_LIMIT_VAL] = "null";
      //   jsonDocforAlert[V_MAX_LIMIT_VAL] = "2.5";
      //   jsonDocforAlert[V_ALERT_MESS] = lstrAlertMsg;
      //   jsonDocforAlert[V_ALERT_TIME] = NULL;
      // }

      // // Serialize JSON to a string
      // serializeJson(jsonDocforAlert, strAlertPostBody);

      // // Validate JSON by deserializing it back
      // StaticJsonDocument<512> validationDoc;
      // DeserializationError error = deserializeJson(validationDoc, strAlertPostBody);

      // if (error) {
      //     Serial.println("Error in JSON creation/validation:");
      //     Serial.println(error.c_str());
      //     return "";  // Return an empty string on error
      // }

      // Serial.println("JSON Created and Validated Successfully:");
      // Serial.println(strAlertPostBody);

      Serial.println("Sending Alert to Server");

      if(comm_communicateToServer(inMapConnectionInfo, inMapDeviceInfo, relURI, strAlertPostBody, httpResposne)){
        
        Serial.println("Server Response");       
        retFromParser = parseAlertResponse(lstrParam, httpResposne, inMapAlertSettings);
        
      }
  return lstrResult;
}

// String alert_handleAllActiveAlerts_LPG(std::map<String, CVSingleAlertSetting>& inMapAlertSettings,
//                          float inLPGReading){

//   String lstrResult = NO_ALERT;

//   String lstrParam;
//   bool isAlarmSet;

//   float triggerValue = 0.0;
//   struct alarm_settings a_config;
  
//   int32_t retStatus = -1;
//   int32_t retFromParser = -1;

//   uint32_t writeIndex = 0;


//   //Create an iterator for Map-AlertSettings
//   std::map<String, CVSingleAlertSetting>::iterator row;

//   //Check all Alerts one by one
//   for(row=inMapAlertSettings.begin(); row!=inMapAlertSettings.end(); row++){

//     triggerValue = 0.0;
//     lstrParam = row->first;
//     isAlarmSet = row->second.canNotify();

//     if(lstrParam == VMP_LPG) {

//       if(!isAlarmSet){
//       //If Alert-Notify is not set, move to next Alert
//         continue;
//       }


//       a_config.lowCutoff = row->second.getLow();
//       a_config.highCutoff = row->second.getHigh();

//       a_config.isLowNull = row->second.isLowNull();
//       a_config.isHighNull = row->second.isHighNull();

//       String lstrLowerSetting = (a_config.isLowNull) ? "null" : String(a_config.lowCutoff, 2); 
//       String lstrHigherSetting = (a_config.isHighNull) ? "null" : String(a_config.highCutoff, 2); 
      
//       String lstrAlertMsg;

//       // Print the Parameter, including settings
//       Serial.println();
//       Serial.println(lstrParam+":"+isAlarmSet+", "+a_config.lowCutoff +":"+a_config.isLowNull +", " +
//                                                 a_config.highCutoff+":" + a_config.isHighNull);

//       try{
//         // Read the current data of that particular item
//         retStatus = calculation_LPG_detectValidTriggerPoint (inLPGReading, &a_config, triggerValue);
//       }
//       catch(...){
//         Serial.println("calculation_detectValidTriggerPoint: Error occured"); 
//       }

//       Serial.print("Ret Stat: "); 
//       Serial.println(retStatus);
//       Serial.print("Trigger Val: "); 
//       Serial.println(triggerValue);

//       // Define LPG levels in ADC value ranges
//       const int level1Threshold = a_config.lowCutoff;   // Replace with actual threshold value for Level 1
//       const int level2Threshold = a_config.lowCutoff * 0.7;  // Replace with actual threshold value for Level 2
//       const int level3Threshold = a_config.lowCutoff * 0.5;  // Replace with actual threshold value for Level 3
//       const int level4Threshold = a_config.lowCutoff * 0.3;  // Replace with actual threshold value for Level 4

//       Serial.println("[LEVEL1: " + String(level1Threshold) + ", LEVEL2: " + String(level2Threshold) + 
//                      ", LEVEL3: " + String(level3Threshold) + ", LEVEL4: " + String(level4Threshold) + "]");

//       if(retStatus == VALID_NEGATIVE_TRIGGER) {

//         if(inLPGReading < level4Threshold )
//         {
//           Serial.println("LPG Level 4: Critical alert - Immediate evacuation required!");
//           // If it hits the lower cut-off
//           lstrResult = LPG_ALERT_4;
//         }
//         else if(inLPGReading < level3Threshold && inLPGReading > level4Threshold)
//         {
//           Serial.println("LPG Level 3: High-level alert - Risk of ignition.");
//           // If it hits the lower cut-off
//           lstrResult = LPG_ALERT_3;
//         }
//         else if(inLPGReading < level2Threshold && inLPGReading > level3Threshold)
//         {
//           Serial.println("LPG Level 2: Moderate-level alert - Substantial leak detected.");
//           // If it hits the lower cut-off
//           lstrResult = LPG_ALERT_2;
//         }
//         else if(inLPGReading < level1Threshold && inLPGReading > level2Threshold)
//         {
//           Serial.println("LPG Level 1: Low-level alert - Minor leak detected.");
//           // If it hits the lower cut-off
//           lstrResult = LPG_ALERT_1;
//         }
//         else
//         {
//           lstrAlertMsg = "LPG/LNG Leak Detected";
//           lstrResult = ALERT;
//         }
//       }
//       else
//       {
//         Serial.println("LPG Level 0: No significant LPG detected.");
//       }
//     }
//   }
  
//   return lstrResult;
// }

String alert_handleAllActiveAlerts_LPG(std::map<String, CVSingleAlertSetting>& inMapAlertSettings,
                         float inLPGReading){

  String lstrResult = NO_ALERT;

  String lstrParam;
  bool isAlarmSet;

  float triggerValue = 0.0;
  struct alarm_settings a_config;
  
  int32_t retStatus = -1;
  int32_t retFromParser = -1;

  uint32_t writeIndex = 0;


  //Create an iterator for Map-AlertSettings
  std::map<String, CVSingleAlertSetting>::iterator row;

  //Check all Alerts one by one
  for(row=inMapAlertSettings.begin(); row!=inMapAlertSettings.end(); row++){

    triggerValue = 0.0;
    lstrParam = row->first;
    isAlarmSet = row->second.canNotify();

    if(lstrParam == VMP_LPG) {

      if(!isAlarmSet){
      //If Alert-Notify is not set, move to next Alert
        continue;
      }


      a_config.lowCutoff = row->second.getLow();
      a_config.highCutoff = row->second.getHigh();

      a_config.isLowNull = row->second.isLowNull();
      a_config.isHighNull = row->second.isHighNull();

      String lstrLowerSetting = (a_config.isLowNull) ? "null" : String(a_config.lowCutoff, 2); 
      String lstrHigherSetting = (a_config.isHighNull) ? "null" : String(a_config.highCutoff, 2); 
      
      String lstrAlertMsg;

      // Print the Parameter, including settings
      Serial.println();
      Serial.println(lstrParam+":"+isAlarmSet+", "+a_config.lowCutoff +":"+a_config.isLowNull +", " +
                                                a_config.highCutoff+":" + a_config.isHighNull);

      try{
        // Read the current data of that particular item
        retStatus = calculation_LPG_detectValidTriggerPoint (inLPGReading, &a_config, triggerValue);
      }
      catch(...){
        Serial.println("calculation_detectValidTriggerPoint: Error occured"); 
      }

      Serial.print("Ret Stat: "); 
      Serial.println(retStatus);
      Serial.print("Trigger Val: "); 
      Serial.println(triggerValue);

      // Define LPG levels in ADC value ranges
      const float level1Threshold = a_config.highCutoff;   // Replace with actual threshold value for Level 1
      const float level2Threshold = a_config.highCutoff * 2;  // Replace with actual threshold value for Level 2
      const float level3Threshold = a_config.highCutoff * 3;  // Replace with actual threshold value for Level 3
      const float level4Threshold = a_config.highCutoff * 4;  // Replace with actual threshold value for Level 4

      // const int level1Threshold = 500;   // Replace with actual threshold value for Level 1
      // const int level2Threshold = 1000;  // Replace with actual threshold value for Level 2
      // const int level3Threshold = 1500;  // Replace with actual threshold value for Level 3
      // const int level4Threshold = 2000;  // Replace with actual threshold value for Level 4

      Serial.println("[LEVEL1: " + String(level1Threshold) + ", LEVEL2: " + String(level2Threshold) + 
                     ", LEVEL3: " + String(level3Threshold) + ", LEVEL4: " + String(level4Threshold) + "]");

      if(retStatus == VALID_POSITIVE_TRIGGER) {

        if(inLPGReading >= level4Threshold )
        {
          Serial.println("LPG Level 4: Critical alert - Immediate evacuation required!");
          // If it hits the lower cut-off
          lstrResult = LPG_ALERT_4;
        }
        else if(inLPGReading >= level3Threshold && inLPGReading < level4Threshold)
        {
          Serial.println("LPG Level 3: High-level alert - Risk of ignition.");
          // If it hits the lower cut-off
          lstrResult = LPG_ALERT_3;
        }
        else if(inLPGReading >= level2Threshold && inLPGReading < level3Threshold)
        {
          Serial.println("LPG Level 2: Moderate-level alert - Substantial leak detected.");
          // If it hits the lower cut-off
          lstrResult = LPG_ALERT_2;
        }
        else if(inLPGReading >= level1Threshold && inLPGReading < level2Threshold)
        {
          Serial.println("LPG Level 1: Low-level alert - Minor leak detected.");
          // If it hits the lower cut-off
          lstrResult = LPG_ALERT_1;
        }
        else if(inLPGReading < level1Threshold)
        {
          lstrAlertMsg = "NO Leak Detected";
          lstrResult = NO_ALERT;
        }
        else
        {
          lstrAlertMsg = "LPG/LNG Leak Detected";
          lstrResult = ALERT;
        }
      }
      else
      {
        Serial.println("LPG Level 0: No significant LPG detected.");
      }
    }
  }
  
  return lstrResult;
}