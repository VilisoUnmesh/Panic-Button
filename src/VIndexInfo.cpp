#include <ArduinoJson.h>
#include <HTTPClient.h>
#include <map>
#include "VDefines.h"
#include "VUtils.h"
#include "VIndexInfo.h"
#include "VInformationManager.h"
#include "VSingleIndexComponentInfo.h"



String getIndexComponentsForSpecifiedParamFromServer( std::map<String, String>& inMapConnectionInfo,
                                    std::map<String, String>& inMapDeviceInfo,
                                    std::map<String, CVSingleIndexComponentInfo>& inMapIndexInfo,
                                    String lstrParam ) {

    String lstrRetVal = STATUS_SUCCESS;

    if( inMapDeviceInfo.size() <= 0 || inMapConnectionInfo.size() <= 0 ||
      inMapConnectionInfo.find(DEVC_API_URL) == inMapConnectionInfo.end() ||
      inMapDeviceInfo.find(V_DEVICE_ID) == inMapDeviceInfo.end() ||
      inMapDeviceInfo.find(V_DEVICE_AUTH) == inMapDeviceInfo.end() ) {

        Serial.println("getIndexComponentsForSpecifiedParamFromServer: Required Keys are missing from the DeviceInfo/Connection Map.");

        lstrRetVal = REQUIRED_KEYS_MISSING_IN_MAP; // Required Keys are missing from the DeviceInfo/Connection Map.
        return lstrRetVal;
    }

    // Request for Risk Index Information from Server.
    HTTPClient http;

    String lstrIndexMessage = "";
    DeserializationError err;

    String strIndexPostBody =  String("{") +
                                "\"DeviceID\": \"" + inMapDeviceInfo[V_DEVICE_ID] + "\"," +
                                "\"DeviceAuth\": \"" + inMapDeviceInfo[V_DEVICE_AUTH] + "\"," +
                                "\"ParamName\": \"" + lstrParam + "\""
                                "}";

    http.begin( inMapConnectionInfo[DEVC_API_URL] + "vdevice/getIndexComponentsInfoForSpecifiedParamIfApplicable");  // Specify destination for HTTP request
    http.addHeader("Content-Type", "application/json"); // Specify content-type header

    #ifdef TYPE
        Serial.println("Sending Request for Index Component information: ");
        Serial.println(strIndexPostBody);
    #endif
    
    int httpResponseCode = http.POST(strIndexPostBody); // Send the actual POST request

    if( httpResponseCode > 0 ) {
        if(httpResponseCode == HTTP_CODE_OK) {

            String strInfoResponse = http.getString();     // Get the response to the request

            Serial.println("Response from Server:");
            Serial.println(strInfoResponse);

            JsonObject objInfoResponseJson;
            String strIndexComponentsInfoJson;      
            DynamicJsonDocument docResponseJson(2048);
            err = deserializeJson(docResponseJson, strInfoResponse);
            if (err) {
                Serial.print("Error while converting Http Response IndexComponentsForParam JSON String to JSON Document");
                Serial.println(err.c_str());
                lstrRetVal = ERR_DESERIALIZE_JSON_FAILED;
            } else {
                objInfoResponseJson = docResponseJson.as<JsonObject>(); 

                if( objInfoResponseJson.containsKey(DEVICE_API_RESPONSE_CODE) &&
                    objInfoResponseJson[DEVICE_API_RESPONSE_CODE].as<String>().equals(DEVICE_API_RESPONSE_SUCCESS_CODE) &&
                    objInfoResponseJson.containsKey(INDEX_COMPONENTS_INFO) ) {

                    // Get required information from JSON Object
                    strIndexComponentsInfoJson = objInfoResponseJson[INDEX_COMPONENTS_INFO].as<String>();

                    JsonObject objIndexComponentsInfoJson;
                    DynamicJsonDocument docIndexComponentsJson(4096);
                    err = deserializeJson(docIndexComponentsJson, strIndexComponentsInfoJson);
                    if (err) {
                        Serial.print("Error while converting IndexComponentsJson String to JSON Document. Error: ");
                        Serial.println(err.c_str());
                        lstrRetVal = ERR_DESERIALIZE_JSON_FAILED;
                    } else {
                       
                        objIndexComponentsInfoJson = docIndexComponentsJson.as<JsonObject>();

                        DynamicJsonDocument docSingleIndexComponentInfo(4096);
                        JsonObject objJsonSingleIndexComponent;
                        
                        for (JsonPair p : objIndexComponentsInfoJson) {

                            String strMeasuredParam = String( p.key().c_str() );

                            String strSingleParamIndexComponent = p.value().as<String>();

                            CVSingleIndexComponentInfo lobjSingleIndexComponent;

                            // Now fill the lobjSingleIndexComponent object and fill it into the map for all Index Components.
                            
                            if( lobjSingleIndexComponent.initializeObjectFromJsonString(strSingleParamIndexComponent) ) {
                                // Fill the Index Component in global map to be used later
                                inMapIndexInfo[strMeasuredParam] = lobjSingleIndexComponent;
                            } else {
                                Serial.println( "Should not happen. Error while converting Json String for Measured Param [" + 
                                    strMeasuredParam + "] to Single Index Component object." );
                                // Clear the entire map as one of the Index Components could not be obtained
                                inMapIndexInfo.clear();
                                lstrRetVal = ERR_CONVERTING_SINGLE_INDEX_COMPONENT_JSON_STRING;
                                break;           
                            }                           
                        }
                    }                   
                } else if( objInfoResponseJson.containsKey(DEVICE_API_RESPONSE_CODE) &&
                    objInfoResponseJson[DEVICE_API_RESPONSE_CODE].as<String>().equals(INDEX_INFO_NOT_FOUND_FOR_THIS_PARAM) ) {

                    Serial.println("The Index Component Info is not found for specified Index [" + lstrParam + "].");
                    lstrRetVal = STATUS_INDEX_INFO_NOT_FOUND_FOR_THIS_PARAM;

                } else if( objInfoResponseJson.containsKey(DEVICE_API_RESPONSE_CODE) &&
                    objInfoResponseJson[DEVICE_API_RESPONSE_CODE].as<String>().equals(INDEX_INFO_NOT_APPLICABLE_FOR_THIS_DEVICE) ) {

                    Serial.println("The Index Components are not Applicable for this Device Model.");
                    lstrRetVal = STATUS_INDEX_COMPONENTS_NOT_APPLICABLE;

                } else {

                    if( objInfoResponseJson.containsKey(DEVICE_API_RESPONSE_FAILURE_MESSAGE) ) {
                        lstrIndexMessage = objInfoResponseJson[DEVICE_API_RESPONSE_FAILURE_MESSAGE].as<String>();
                    } else {
                        lstrIndexMessage = "Should not happen. Http Get IndexComponentsInfo failed.";
                    }
                    Serial.println(lstrIndexMessage);

                    lstrRetVal = objInfoResponseJson.containsKey(DEVICE_API_RESPONSE_CODE) ?
                                objInfoResponseJson[DEVICE_API_RESPONSE_CODE].as<String>() : DEVICE_API_RESPONSE_UNKNOWN_STATUS;

                }

            }

        } else {

            lstrRetVal = DEVICE_API_RESPONSE_HTTP_NOT_OK;
            Serial.printf("\r\nHTTP Post failed while getting IndexComponentsInfo. Result Not HTTP_CODE_OK.");

        }

    } else {

        lstrRetVal = DEVICE_API_RESPONSE_HTTP_REQUEST_FAILED;   
        Serial.printf("\r\nHTTP Post failed while getting IndexComponentsInfo. Error: %s", http.errorToString(httpResponseCode).c_str());
    }
    
    
    http.end();  // Free resources

    return lstrRetVal;

}