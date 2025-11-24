#include <Arduino.h>
#include <map>
#include "VCalibrationSensorCalculation.h"
#include "VCalibrationAPIExecution.h"
#include "VInformationManager.h"
#include "VCompensation.h"
#include "VDefines.h"
#include "VSensors.h"
#include "VDelay.h"
#include "VUtils.h"

extern std::map<String, String> mapDeviceInfo;                                  
extern std::map<String, String> mapConnectionInfo; 
extern std::map<String, uint32_t> mapCalibrationInfo;
extern std::map<String, double> mapCalibrationSensorValueInfo;

extern DELAY objNO2StartCalibDelay;
extern DELAY objNO2WaitCalibDelay;
extern DELAY objNO2ReadDelay;
extern DELAY objCOStartCalibDelay;
extern DELAY objCOWaitCalibDelay;
extern DELAY objCOCaliReadDelay;
extern DELAY objO3StartCalibDelay;
extern DELAY objO3WaitCalibDelay;
extern DELAY objO3CaliReadDelay;
extern DELAY objH2SStartCalibDelay;
extern DELAY objH2SWaitCalibDelay;
extern DELAY objH2SCaliReadDelay;
extern DELAY objSO2StartCalibDelay;
extern DELAY objSO2WaitCalibDelay;
extern DELAY objSO2CaliReadDelay;

String strCalibResultStat = "";
String strCalibResultStatVOC = "";
String strBodySaveCalibResult = "";
String strBodyCalibResultCO2Temp = "";
String strBodyDevcCalibError = "";
String strSaveTimeOutError = "";
String strSaveCalibStepRes = "";
String strSPIFFSStat = CALIB_STATUS_OK;
String strSPIFFSSensorStat = CALIB_STATUS_OK;
String strCalibMapStat = "";
String strCalibSensorMapStat = "";
float HDCTempVal = 0.0f;
float HDCHumVal = 0.0f;
float tempVal = 0.0f;
float humVal = 0.0f;
uint8_t tempCali = 0;

uint16_t getActualCO2=0;
float getCurrentCO2temp=0.0f;
float getCaliCO2temp=0.0f;

double MaxRSValforNO2 = 0.0;
double referenceRSNO2 = 0.0;
double newRefRsNO2 = 0.0;
double oldRefRsNO2 = 0.0;
float UserInputforNO2Step1 = 0.0f;
double MaxRSValforNO2FirstPPM = 0.0;
float UserInputforNO2Step2 = 0.0f;
double MaxRSValforNO2SecondPPM = 0.0;
// extern String NO2Stat;
String NO2CaliStat = "";
String CalibStatNO2Step1 = "";
String CalibStatNO2Step2 = "";
float NO2calculatedPPMVal = 0.0f;
float NO2calRecalibPPMVal = 0.0f;
double CurrentNO2RsVal = 0.0;
double CurrentNO2RsValComp = 0.0;

String MeasuredZeroAirParam = "";
String Param = "";
String CalibStat = "";
float OutVoltage = 0.0f;
extern float Step1VoltageInStep1;
extern String Step2StatusForZeroGasStep2;
String Step2StatusForRecalibZeroGasStep1 = CALIB_STATUS_OK;
extern float PostCalZeroAirOutput;
String strServerParamName = "";
String Step1ServerStatInfo = "";

float CurTemp = 0.0f;
float CurHum = 0.0f;

float referenceVoltageCO=0;
float newRefVoltCO=0.0f;
String COCaliStat = "";
extern String COStat;
String CalibStatCOStep1 = "";
float MaxCOVoltageStep2 = 0.0f;
float referenceVoltStep2CO = 0.0f;
float newRefVoltStep2CO=0.0f;
float OldRefVoltStep2CO = 0.0f;
String CalibStatCOStep2 = "";
float UserInputforCOStep2 = 0.0f;
float MaxVoltValforCOSecondPPM = 0.0f;
float COSensitivityFac = 0.0f;
float CurrentCOVoltVal = 0.0f;
float COcalculatedPPMVal = 0.0f;
float CORecalibSensitivityFac = 0.0f;
float CurrentRecalibCOVoltVal = 0.0f;
float CORecalibcalculatedPPMVal = 0.0f;

float referenceVoltO3=0;
float newRefVoltO3=0.0f;
String O3CaliStat = "";
extern String O3Stat;
String CalibStatO3Step1 = "";
float MinO3VoltageStep2 = 0.0f;
float referenceVoltStep2O3=0;
float newRefVoltStep2O3=0.0f;
float OldRefVoltStep2O3 = 0.0f;
String CalibStatO3Step2 = "";
float UserInputforO3Step2 = 0.0f;
float MinVoltValforO3SecondPPM = 0.0f;
float O3SensitivityFac = 0.0f;
float CurrentO3VoltVal = 0.0f;
float O3calculatedPPMVal = 0.0f;
float O3RecalibSensitivityFac = 0.0f;
float CurrentRecalibO3VoltVal = 0.0f;
float O3RecalibcalculatedPPMVal = 0.0f;

float referenceVoltH2S=0;
float newRefVoltH2S=0.0f;
String H2SCaliStat = "";
extern String H2SStat;
String CalibStatH2SStep1 = "";
float MaxH2SVoltageStep2 = 0.0f;
float referenceVoltStep2H2S=0;
float newRefVoltStep2H2S=0.0f;
float OldRefVoltStep2H2S = 0.0f;
String CalibStatH2SStep2 = "";
float UserInputforH2SStep2 = 0.0f;
float MaxVoltValforH2SSecondPPM = 0.0f;
float H2SSensitivityFac = 0.0f;
float CurrentH2SVoltVal = 0.0f;
float H2ScalculatedPPMVal = 0.0f;
float H2SRecalibSensitivityFac = 0.0f;
float CurrentRecalibH2SVoltVal = 0.0f;
float H2SRecalibcalculatedPPMVal = 0.0f;

float referenceVoltSO2=0;
float newRefVoltSO2=0.0f;
String SO2CaliStat = "";
extern String SO2Stat;
String CalibStatSO2Step1 = "";
float MaxSO2VoltageStep2 = 0.0f;
float referenceVoltStep2SO2=0;
float newRefVoltStep2SO2=0.0f;
float OldRefVoltStep2SO2 = 0.0f;
String CalibStatSO2Step2 = "";
float UserInputforSO2Step2 = 0.0f;
float MaxVoltValforSO2SecondPPM = 0.0f;
float SO2SensitivityFac = 0.0f;
float CurrentSO2VoltVal = 0.0f;
float SO2calculatedPPMVal = 0.0f;
float SO2RecalibSensitivityFac = 0.0f;
float CurrentRecalibSO2VoltVal = 0.0f;
float SO2RecalibcalculatedPPMVal = 0.0f;

String UnixTimeStamp = "";
extern String RTCUnixTimeStamp;
extern String UTCDateTime;
String RtcCalibTimeDate = "";
String RtcCalibDate = "";
String RtcCalibTime = "";
uint32_t RTCSetUNIXTime;

// Do not send any other API while calibration of 2 step gas is going ON.
bool BlockCaliAPIfor2StepGas = false;
extern bool isDevcinCalibrationMode;
// For Acknowledgement for Calibration.
extern bool isAckforcalibSent;
// For invoking getCurrentCalibStepInfo API again after 8 sec to check if user has pressed any button.
extern bool invokegetCalibStepInfoAgain;
// This flag checks whether sensor calculation has started or not.
extern bool hasSensorCalculationsBegun;
// Make the hasTimeOutOccuredduringSensorCal flag true if timeout occurs while a step was going on,after 30 minutes.
extern bool hasTimeOutOccuredDuringSensorCal;
// Make the hasTimeOutOccured flag true if timeout occurs before a step was started,after 30 minutes.
extern bool hasTimeOutOccuredAfterSensorCal;
// Check if Step ONE is called again keeping Step TWO as it is.
extern bool invokeStepOneAgain;

String CalibStatTempStep1 = "";
String CalibStatTempStep2 = "";
String CalibStatTempStep3 = "";
String CalibStatRHStep1 = "";
String CalibStatRHStep2 = "";
String CalibStatRHStep3 = "";
String TimeOutStat = CALIB_TIMEOUT_WAITING_STEP_INPUT;

SENSOR_RETRIEVE_MIN_MAX_VAL objRetrieveMinMaxVal;

uint8_t CalibCount = 0;

float BeginSensorCalibration(std::map<String, uint32_t>& inMapCalibrationInfo,
                            std::map<String, double>& inMapCalibrationSensorValInfo,
                            std::map<String, String>& inMapConnectionInfo,
                            std::map<String, String>& inMapDeviceInfo,
                            String strParamName,
                            float UserEnteredValStep1,
                            float UserEnteredValStep2, 
                            float UserEnteredValStep3,
                            String CalibStepNum,                             
                            String Step1StatInfo,
                            String Step2StatInfo,
                            String Step3StatInfo,
                            float PostCalibCalcValue) {

    // if(strParamName == VMP_TEMP) {

    //     // Do not calculate again if timeout has occured.
    //     if((!hasTimeOutOccuredDuringSensorCal) && (!hasTimeOutOccuredAfterSensorCal)) {

    //         // sensor_getParamFromHDC2080(HDCTempVal, HDCHumVal);
    //         // Serial.printf("Current Temp: %0.2fdegC\r\n", HDCTempVal); 
    //         // sensor_readTempCali(tempCali);
    //         // Serial.printf("Curr Temp Cali: %x\r\n", tempCali);   tempCali = 0;
    //         // inMapCalibrationInfo[VMP_TEMP] = sensor_calibrateSensor(VMP_TEMP, HDCTempVal, UserEnteredValStep1);
    //         // // Save the calculations in SPIFFS.
    //         // strCalibMapStat = writeCalibrationInfoToFile(inMapCalibrationInfo);
    //         // CheckWriteToCalibrationMapStatus(strCalibMapStat);
    //         // if(sensor_validateCaliHDC2080(VMP_TEMP)){

    //         //     Serial.printf("Temp Calibration Done, %x.\r\n", inMapCalibrationInfo[VMP_TEMP]);
    //         //     strCalibResultStat = CALIB_STATUS_OK;
    //         // } else {

    //         //     Serial.printf("Temp Calibration Failed.\r\n");
    //         //     strCalibResultStat = CALIB_STATUS_FAILED;
    //         // }

    //     } 
    //     // Forming the JSON Body according the Input Step.
    //     if(CalibStepNum == DEVICE_API_CALIB_STATUS_STEP1) {

    //         // Use the current status for the current step and Old Status from the API for inserting it in the JSON Body.
    //         CalibStatTempStep1 = strCalibResultStat;

    //         // If SPIFFS has encountered any error while writing then send that error as highest priority.
    //         CalibStatTempStep1 = (strSPIFFSStat != CALIB_STATUS_OK) ? strSPIFFSStat : CalibStatTempStep1;

    //         // If timeout has occured during the sensor calculation, then substitute here only and send the JSON body.
    //         CalibStatTempStep1 = (hasTimeOutOccuredDuringSensorCal == true) ? CALIB_TIMEOUT_WAITING_STEP_INPUT : CalibStatTempStep1;

    //         strBodySaveCalibResult = String("{") +
    //                                 "\"DeviceID\": \"" + inMapDeviceInfo[V_DEVICE_ID] + "\"," +
    //                                 "\"DeviceAuth\": \"" + inMapDeviceInfo[V_DEVICE_AUTH] + "\"," +
    //                                 "\"MeasuredParam\": \"" + strParamName + "\"," +
    //                                 "\"CalibValues\": {" "\"Step1Inp\": " + UserEnteredValStep1 + "}, " +
    //                                 "\"DevcCalibStatus\": {" "\"Step1\": \"" + CalibStatTempStep1 + "\" }, " +
    //                                 "\"CalibTime\": null "
    //                                 "}";

    //         if(hasTimeOutOccuredDuringSensorCal) {

    //             Serial.println("Timeout has occured while executing Temperature Step ONE.Firing TimeOut API");
    //             // If the timeout has occured during the calibration process, then change the current status to TIMEOUT_WAITING_STEP_INPUT and fire the API.
    //             // This doesn't work.The variable doesn't get substituted with timeout condition.
    //             // CalibStatTempStep1 = TimeOutStat;
    //             FireSaveCalibErrorToServer(strBodySaveCalibResult);                            
            
    //         } else if(hasTimeOutOccuredAfterSensorCal) {

    //             // Now suppose user has pressed TEMP button but hasn't sent the TEMP value the other day and device has rebooted previously and timeout occurs,
    //             // Then the stat, inputs are obtained from API getCurrentCalibStepInfo except the calculated values.They are taken from maps.But if timeout occurs just
    //             // after the sensor calculation is done, then the present stat is sent.So check the String length.
    //             CalibStatTempStep1 = (CalibStatTempStep1.length() <= 0) ? Step1StatInfo : CalibStatTempStep1;
                
    //             strBodyDevcCalibError = String("{") +
    //                                     "\"DeviceID\": \"" + inMapDeviceInfo[V_DEVICE_ID] + "\"," +
    //                                     "\"DeviceAuth\": \"" + inMapDeviceInfo[V_DEVICE_AUTH] + "\"," +
    //                                     "\"MeasuredParam\": \"" + strParamName + "\"," +
    //                                     "\"CalibValues\": {" "\"Step1Inp\": " + UserEnteredValStep1 + "}, " +
    //                                     "\"DevcCalibStatus\": {" +
    //                                                         "\"Step1\": \"" + CalibStatTempStep1 + "\" ," +
    //                                                         "\"StepStatus\": \"" + TimeOutStat + "\" }, " +
    //                                     "\"CalibTime\": null "
    //                                     "}";

    //             Serial.println("Timeout has occured after executing Temperature Step ONE.Firing TimeOut API");
    //             // If the timeout has occured after the calibration step, then change the current status to TIMEOUT_WAITING_STEP_INPUT and fire the API.                    
    //             FireSaveCalibErrorToServer(strBodyDevcCalibError);

    //         } else {
            
    //             // The HTTP Post Body is written just above the Timeout conditions.
    //             Serial.println("The HTTP Body for Step ONE for Temperature has been formed.Firing the API:saveCurrentCalibStepResult.Making the hasSensorCalculationsBegun flag false.");
    //             hasSensorCalculationsBegun = false;

    //             // Send this Post Body and send it to the Server via HTTPS.
    //             FiresaveCurrentCalibStepResultStat(strBodySaveCalibResult);

    //             // Check error status of temperature
    //             // Come out of Calibration Mode if Temperature calibration has encountered any error.
    //             if(CalibStatTempStep1 != CALIB_STATUS_OK) {

    //                 Serial.println("Error encountered for Step ONE for Temperature.");
    //             }

    //         }

    //     } else if(CalibStepNum == DEVICE_API_CALIB_STATUS_STEP2) {
            
    //         // Use the current status for the current step and Old Status from the API for inserting it in the JSON Body.
    //         CalibStatTempStep2 = strCalibResultStat;

    //         // If SPIFFS has encountered any error while writing then send that error as highest priority.
    //         CalibStatTempStep2 = (strSPIFFSStat != CALIB_STATUS_OK) ? strSPIFFSStat : CalibStatTempStep2;

    //         // If timeout has occured during the sensor calculation, then substitute here only and send the JSON body.
    //         CalibStatTempStep2 = (hasTimeOutOccuredDuringSensorCal == true) ? CALIB_TIMEOUT_WAITING_STEP_INPUT : CalibStatTempStep2;

    //         strBodySaveCalibResult = String("{") +
    //                                 "\"DeviceID\": \"" + inMapDeviceInfo[V_DEVICE_ID] + "\"," +
    //                                 "\"DeviceAuth\": \"" + inMapDeviceInfo[V_DEVICE_AUTH] + "\"," +
    //                                 "\"MeasuredParam\": \"" + strParamName + "\"," +
    //                                 "\"CalibValues\": {" +
    //                                                 "\"Step1Inp\": " + UserEnteredValStep1 + "," +
    //                                                 "\"Step2Inp\": " + UserEnteredValStep2 + " }, " +
    //                                 "\"DevcCalibStatus\": {" +
    //                                                     "\"Step1\": \"" + Step1StatInfo + "\" ," +
    //                                                     "\"Step2\": \"" + CalibStatTempStep2 + "\" }, " +
    //                                 "\"CalibTime\": null "
    //                                 "}";

    //         if(hasTimeOutOccuredDuringSensorCal) {

    //             Serial.println("Timeout has occured while executing Temperature Step TWO.Firing TimeOut API");
    //             // If the timeout has occured during the calibration process, then change the current status to TIMEOUT_WAITING_STEP_INPUT and fire the API.
    //             FireSaveCalibErrorToServer(strBodySaveCalibResult);                            

    //         } else if(hasTimeOutOccuredAfterSensorCal) {

    //             // Now suppose user has pressed TEMP button but hasn't sent the TEMP value the other day and device has rebooted previously and timeout occurs,
    //             // Then the stat, inputs are obtained from API getCurrentCalibStepInfo except the calculated values.They are taken from maps.But if timeout occurs just
    //             // after the sensor calculation is done, then the present stat is sent.So check the String length.
    //             CalibStatTempStep2 = (CalibStatTempStep2.length() <= 0) ? Step2StatInfo : CalibStatTempStep2;
                
    //             strBodyDevcCalibError = String("{") +
    //                                     "\"DeviceID\": \"" + inMapDeviceInfo[V_DEVICE_ID] + "\"," +
    //                                     "\"DeviceAuth\": \"" + inMapDeviceInfo[V_DEVICE_AUTH] + "\"," +
    //                                     "\"MeasuredParam\": \"" + strParamName + "\"," +
    //                                     "\"CalibValues\": {" +
    //                                                     "\"Step1Inp\": " + UserEnteredValStep1 + "," +
    //                                                     "\"Step2Inp\": " + UserEnteredValStep2 + " }, " +
    //                                     "\"DevcCalibStatus\": {" +
    //                                                         "\"Step1\": \"" + Step1StatInfo + "\" ," +
    //                                                         "\"Step1\": \"" + CalibStatTempStep2 + "\" ," +
    //                                                         "\"StepStatus\": \"" + TimeOutStat + "\" }, " +
    //                                     "\"CalibTime\": null "
    //                                     "}";

    //             Serial.println("Timeout has occured after executing Temperature Step TWO.Firing TimeOut API");
    //             // If the timeout has occured after the calibration step, then change the current status to TIMEOUT_WAITING_STEP_INPUT and fire the API.                    
    //             FireSaveCalibErrorToServer(strBodyDevcCalibError);

    //         } else {
            
    //             // The HTTP Post Body is written just above the Timeout conditions.
    //             Serial.println("The HTTP Body for Step TWO for Temperature has been formed.Firing the API:saveCurrentCalibStepResult.Making the hasSensorCalculationsBegun flag false.");
    //             hasSensorCalculationsBegun = false;
                
    //             // Send this Post Body and send it to the Server via HTTPS.
    //             FiresaveCurrentCalibStepResultStat(strBodySaveCalibResult);    
                
    //             // Check error status of temperature
    //             // Come out of Calibration Mode if Temperature calibration has encountered any error.
    //             if(CalibStatTempStep2 != CALIB_STATUS_OK) {

    //                 Serial.println("Error encountered for Step TWO for Temperature.");
    //             }

    //         }

    //     } else if(CalibStepNum == DEVICE_API_CALIB_STATUS_STEP3) {

    //         // Use the current status for the current step and Old Status from the API for inserting it in the JSON Body.
    //         CalibStatTempStep3 = strCalibResultStat;

    //         // Do not calculate again if timeout has occured.
    //         if((!hasTimeOutOccuredDuringSensorCal) && (!hasTimeOutOccuredAfterSensorCal)) {

    //             if(CalibStatTempStep3 == CALIB_STATUS_OK) {

    //                 // sensor_getParamFromHDC2080(tempVal, humVal);
    //                 if(abs(tempVal - UserEnteredValStep3) <= 0.8) {

    //                     Serial.println("Also Sensor Temp Val is within tolerance");
    //                     CalibStatTempStep3 = CALIB_STATUS_OK;
    //                 } else {

    //                     Serial.println("But Sensor Temp Val is not within tolerance");
    //                     CalibStatTempStep3 = CALIBVAL_NOT_WITHIN_TOLERANCE;
    //                 }

    //             }

    //             // Also Perform Calibration of Temperature Param of CO2 and send the body too.
    //             getCurrentCO2temp = getCO2Readings(getActualCO2);
    //             Serial.printf("Current Temp from SCD30: %0.2fdegC\r\n", getCurrentCO2temp);
    //             inMapCalibrationInfo[VMP_OFFSET] = Cal_temperatureoffset(getCurrentCO2temp, UserEnteredValStep3);
    //             // Save the calculations in SPIFFS.
    //             writeCalibrationInfoToFile(inMapCalibrationInfo);
    //             getCaliCO2temp = getCO2Readings(getActualCO2);
    //         }

    //         // If SPIFFS has encountered any error while writing then send that error as highest priority.
    //         CalibStatTempStep3 = (strSPIFFSStat != CALIB_STATUS_OK) ? strSPIFFSStat : CalibStatTempStep3;

    //         if((CalibStatTempStep3 != CALIB_STATUS_OK) || hasTimeOutOccuredDuringSensorCal || hasTimeOutOccuredAfterSensorCal) {

    //             // If timeout has occured during the sensor calculation, then substitute here only and send the JSON body.
    //             CalibStatTempStep3 = (hasTimeOutOccuredDuringSensorCal == true) ? CALIB_TIMEOUT_WAITING_STEP_INPUT : CalibStatTempStep3;

    //             // Send this ERROR Body Json for timeouts or for any Calibration Error.Check if the last step has 'OK' Status.If not, do not send the PostCalOutput and send the FinalParamCalibStatus as false.
    //             strBodySaveCalibResult = String("{") +
    //                                     "\"DeviceID\": \"" + inMapDeviceInfo[V_DEVICE_ID] + "\"," +
    //                                     "\"DeviceAuth\": \"" + inMapDeviceInfo[V_DEVICE_AUTH] + "\"," +
    //                                     "\"MeasuredParam\": \"" + strParamName + "\"," +
    //                                     "\"CalibValues\": {" +
    //                                                     "\"Step1Inp\": " + UserEnteredValStep1 + "," +
    //                                                     "\"Step2Inp\": " + UserEnteredValStep2 + "," +
    //                                                     "\"Step3Inp\": " + UserEnteredValStep3 + " }, " +
    //                                     "\"DevcCalibStatus\": {" +
    //                                                         "\"Step1\": \"" + Step1StatInfo + "\" ," +
    //                                                         "\"Step2\": \"" + Step2StatInfo + "\" ," +
    //                                                         "\"Step3\": \"" + CalibStatTempStep3 + "\" , " +
    //                                                         "\"AllStepsDone\": true ," +
    //                                                         "\"FinalParamCalibStatus\": false }, " +
    //                                     "\"CalibTime\": null "
    //                                     "}";

    //             if(hasTimeOutOccuredDuringSensorCal) {

    //                 Serial.println("Timeout has occured while executing Temperature Step THREE.Firing TimeOut API");
    //                 // If the timeout has occured during the calibration process, then change the current status to TIMEOUT_WAITING_STEP_INPUT and fire the API.
    //                 FireSaveCalibErrorToServer(strBodySaveCalibResult);                            
                
    //             } else if(hasTimeOutOccuredAfterSensorCal) {

    //                 // No need to fire any API, just bring the device out of Calibration Mode thats all.
    //                 Serial.println("Timeout has occured after executing Temperature Step THREE.Moving Device out of Calibration Mode.");
    //                 MoveDeviceOutOfCalibrationMode();

    //             } else {

    //                 // The HTTP Post Body is written just above the Timeout conditions.
    //                 Serial.println("The HTTP Body for Step THREE failure for Temperature has been formed.Firing the API:saveCurrentCalibStepResult.Making the hasSensorCalculationsBegun flag false.");
    //                 hasSensorCalculationsBegun = false;

    //                 // Send this Post Body and send it to the Server via HTTPS.
    //                 FiresaveCurrentCalibStepResultStat(strBodySaveCalibResult);
                    
    //                 // Check error status of temperature
    //                 // Come out of Calibration Mode if Temperature calibration has encountered any error.
    //                 Serial.println("Error encountered for Step THREE for Temperature.");

    //             }

    //         } else if(CalibStatTempStep3 == CALIB_STATUS_OK) {
    //             // Check if the last step has 'OK' Status.Only then send the PostCalOutput and send the FinalParamCalibStatus as true.
    //             strBodySaveCalibResult = String("{") +
    //                                     "\"DeviceID\": \"" + inMapDeviceInfo[V_DEVICE_ID] + "\"," +
    //                                     "\"DeviceAuth\": \"" + inMapDeviceInfo[V_DEVICE_AUTH] + "\"," +
    //                                     "\"MeasuredParam\": \"" + strParamName + "\"," +
    //                                     "\"CalibValues\": {" +
    //                                                     "\"Step1Inp\": " + UserEnteredValStep1 + "," +
    //                                                     "\"Step2Inp\": " + UserEnteredValStep2 + "," +
    //                                                     "\"Step3Inp\": " + UserEnteredValStep3 + "," +
    //                                                     "\"PostCalOutput\": " + tempVal + " }, " +
    //                                     "\"DevcCalibStatus\": {" +
    //                                                         "\"Step1\": \"" + Step1StatInfo + "\" ," +
    //                                                         "\"Step2\": \"" + Step2StatInfo + "\" ," +
    //                                                         "\"Step3\": \"" + CalibStatTempStep3 + "\" , " +
    //                                                         "\"AllStepsDone\": true ," +
    //                                                         "\"FinalParamCalibStatus\": true }, " +
    //                                     "\"CalibTime\": null "                
    //                                     "}";
                
    //             // This body is now made for CO2 Temperature compensation.We are not including any error conditions for this calibration.
    //             strBodyCalibResultCO2Temp = String("{") +
    //                                     "\"DeviceID\": \"" + inMapDeviceInfo[V_DEVICE_ID] + "\"," +
    //                                     "\"DeviceAuth\": \"" + inMapDeviceInfo[V_DEVICE_AUTH] + "\"," +
    //                                     "\"MeasuredParam\": \"CO2\"," +
    //                                     "\"CalibValues\":{" +
    //                                                     "\"TemprInput\": " + UserEnteredValStep3 + "," +
    //                                                     "\"PostCalTemprOutput\": " + getCaliCO2temp + " }," +
    //                                     "\"DevcCalibStatus\": {" +
    //                                                         "\"TemprStep\": \"OK\" ," +
    //                                                         "\"AllStepsDone\": true ," +
    //                                                         "\"FinalParamCalibStatus\": true }, " +
    //                                     "\"CalibTime\": null "
    //                                     "}";

            
    //             Serial.println("The HTTP Body for Step THREE for Temperature and CO2 Temperature has been formed.Firing the API:saveCurrentCalibStepResult.Making the hasSensorCalculationsBegun flag false.");
    //             hasSensorCalculationsBegun = false;

    //             // Send this Post Body first of Temperature last step and then next CO2 TEMP and send it to the Server via HTTPS.
    //             FiresaveCurrentCalibStepResultStat(strBodySaveCalibResult);
    //             // For CO2 Temperature .
    //             FiresaveCurrentCalibStepResultStat(strBodyCalibResultCO2Temp);                           
                                
    //         } else {

    //             Serial.println("Please check the Step THREE Status for Temperature");
    //         }
    //     } else {

    //         Serial.println("Undefined Step for Temperature Param");
    //     }

    // } else if(strParamName == VMP_HUM) {

    //     // Do not calculate again if timeout has occured.
    //     if((!hasTimeOutOccuredDuringSensorCal) && (!hasTimeOutOccuredAfterSensorCal)) {

    //         // sensor_getParamFromHDC2080(HDCTempVal, HDCHumVal);
    //         // Serial.printf("Current Humidity: %0.2f%%\r\n", HDCHumVal);
    //         // sensor_readHumCali(tempCali);
    //         // Serial.printf("Curr Temp Cali: %x\r\n", tempCali);   tempCali = 0; 
    //         // inMapCalibrationInfo[VMP_HUM] = sensor_calibrateSensor(VMP_HUM, HDCHumVal, UserEnteredValStep1);
    //         // // Save the calculations in SPIFFS.
    //         // strCalibMapStat = writeCalibrationInfoToFile(inMapCalibrationInfo);
    //         // CheckWriteToCalibrationMapStatus(strCalibMapStat);
    //         // if(sensor_validateCaliHDC2080(VMP_HUM)){

    //         //     Serial.printf("RH Calibration Done, %x.\r\n", inMapCalibrationInfo[VMP_HUM]);
    //         //     strCalibResultStat = CALIB_STATUS_OK;
    //         // } else {
            
    //         //     Serial.printf("RH Calibration Failed.\r\n");
    //         //     strCalibResultStat = CALIB_STATUS_FAILED;
    //         // }

    //     }
    //     // Forming the JSON Body according the Input Step.
    //     if(CalibStepNum == DEVICE_API_CALIB_STATUS_STEP1) {

    //         // Use the current status for the current step and Old Status from the API for inserting it in the JSON Body.
    //         CalibStatRHStep1 = strCalibResultStat;

    //         // If SPIFFS has encountered any error while writing then send that error as highest priority.
    //         CalibStatRHStep1 = (strSPIFFSStat != CALIB_STATUS_OK) ? strSPIFFSStat : CalibStatRHStep1;

    //         // If timeout has occured during the sensor calculation, then substitute here only and send the JSON body.
    //         CalibStatRHStep1 = (hasTimeOutOccuredDuringSensorCal == true) ? CALIB_TIMEOUT_WAITING_STEP_INPUT : CalibStatRHStep1;

    //         strBodySaveCalibResult = String("{") +
    //                                 "\"DeviceID\": \"" + inMapDeviceInfo[V_DEVICE_ID] + "\"," +
    //                                 "\"DeviceAuth\": \"" + inMapDeviceInfo[V_DEVICE_AUTH] + "\"," +
    //                                 "\"MeasuredParam\": \"" + strParamName + "\"," +
    //                                 "\"CalibValues\": {" "\"Step1Inp\": " + UserEnteredValStep1 + "}, " +
    //                                 "\"DevcCalibStatus\": {" "\"Step1\": \"" + CalibStatRHStep1 + "\" }, " +
    //                                 "\"CalibTime\": null " 
    //                                 "}";

    //         if(hasTimeOutOccuredDuringSensorCal) {

    //             Serial.println("Timeout has occured while executing Humidity Step ONE.Firing TimeOut API");
    //             // If the timeout has occured during the calibration process, then change the current status to TIMEOUT_WAITING_STEP_INPUT and fire the API.
    //             FireSaveCalibErrorToServer(strBodySaveCalibResult);                            
            
    //         } else if(hasTimeOutOccuredAfterSensorCal) {

    //             // Now suppose user has pressed RH button but hasn't sent the RH value the other day and device has rebooted previously and timeout occurs,
    //             // Then the stat, inputs are obtained from API getCurrentCalibStepInfo except the calculated values.They are taken from maps.But if timeout occurs just
    //             // after the sensor calculation is done, then the present stat is sent.So check the String length.
    //             CalibStatRHStep1 = (CalibStatRHStep1.length() <= 0) ? Step1StatInfo : CalibStatRHStep1;
                
    //             strBodyDevcCalibError = String("{") +
    //                                     "\"DeviceID\": \"" + inMapDeviceInfo[V_DEVICE_ID] + "\"," +
    //                                     "\"DeviceAuth\": \"" + inMapDeviceInfo[V_DEVICE_AUTH] + "\"," +
    //                                     "\"MeasuredParam\": \"" + strParamName + "\"," +
    //                                     "\"CalibValues\": {" "\"Step1Inp\": " + UserEnteredValStep1 + "}, " +
    //                                     "\"DevcCalibStatus\": {" +
    //                                                         "\"Step1\": \"" + CalibStatRHStep1 + "\" ," +
    //                                                         "\"StepStatus\": \"" + TimeOutStat + "\" }, " +
    //                                     "\"CalibTime\": null "
    //                                     "}";

    //             Serial.println("Timeout has occured after executing Humidity Step ONE.Firing TimeOut API");
    //             // If the timeout has occured after the calibration step, then change the current status to TIMEOUT_WAITING_STEP_INPUT and fire the API.                    
    //             FireSaveCalibErrorToServer(strBodyDevcCalibError);

    //         } else {

    //             // The HTTP Post Body is written just above the Timeout conditions.
    //             Serial.println("The HTTP Body for Step ONE for Humidity has been formed.Firing the API:saveCurrentCalibStepResult.Making the hasSensorCalculationsBegun flag false.");
    //             hasSensorCalculationsBegun = false;

    //             // Send this Post Body and send it to the Server via HTTPS.
    //             FiresaveCurrentCalibStepResultStat(strBodySaveCalibResult);
                
    //             // Check error status of Humidity.
    //             // Come out of Calibration Mode if Humidity calibration has encountered any error.
    //             if(CalibStatRHStep1 != CALIB_STATUS_OK) {

    //                 Serial.println("Error encountered for Step ONE for Humidity.");
    //             }

    //         }

    //     } else if(CalibStepNum == DEVICE_API_CALIB_STATUS_STEP2) {
            
    //         // Use the current status for the current step and Old Status from the API for inserting it in the JSON Body.
    //         CalibStatRHStep2 = strCalibResultStat;

    //         // If SPIFFS has encountered any error while writing then send that error as highest priority.
    //         CalibStatRHStep2 = (strSPIFFSStat != CALIB_STATUS_OK) ? strSPIFFSStat : CalibStatRHStep2;

    //         // If timeout has occured during the sensor calculation, then substitute here only and send the JSON body.
    //         CalibStatRHStep2 = (hasTimeOutOccuredDuringSensorCal == true) ? CALIB_TIMEOUT_WAITING_STEP_INPUT : CalibStatRHStep2;

    //         strBodySaveCalibResult = String("{") +
    //                                 "\"DeviceID\": \"" + inMapDeviceInfo[V_DEVICE_ID] + "\"," +
    //                                 "\"DeviceAuth\": \"" + inMapDeviceInfo[V_DEVICE_AUTH] + "\"," +
    //                                 "\"MeasuredParam\": \"" + strParamName + "\"," +
    //                                 "\"CalibValues\": {" +
    //                                                 "\"Step1Inp\": " + UserEnteredValStep1 + "," +
    //                                                 "\"Step2Inp\": " + UserEnteredValStep2 + " }, " +
    //                                 "\"DevcCalibStatus\": {" +
    //                                                     "\"Step1\": \"" + Step1StatInfo + "\" ," +
    //                                                     "\"Step2\": \"" + CalibStatRHStep2 + "\" }, " +
    //                                 "\"CalibTime\": null " 
    //                                 "}";
            
    //         if(hasTimeOutOccuredDuringSensorCal) {

    //             Serial.println("Timeout has occured while executing Humidity Step TWO.Firing TimeOut API");
    //             // If the timeout has occured during the calibration process, then change the current status to TIMEOUT_WAITING_STEP_INPUT and fire the API.
    //             FireSaveCalibErrorToServer(strBodySaveCalibResult);                            
            
    //         } else if(hasTimeOutOccuredAfterSensorCal) {

    //             // Now suppose user has pressed RH button but hasn't sent the RH value the other day and device has rebooted previously and timeout occurs,
    //             // Then the stat, inputs are obtained from API getCurrentCalibStepInfo except the calculated values.They are taken from maps.But if timeout occurs just
    //             // after the sensor calculation is done, then the present stat is sent.So check the String length.
    //             CalibStatRHStep2 = (CalibStatRHStep2.length() <= 0) ? Step2StatInfo : CalibStatRHStep2;
                
    //             strBodyDevcCalibError = String("{") +
    //                                     "\"DeviceID\": \"" + inMapDeviceInfo[V_DEVICE_ID] + "\"," +
    //                                     "\"DeviceAuth\": \"" + inMapDeviceInfo[V_DEVICE_AUTH] + "\"," +
    //                                     "\"MeasuredParam\": \"" + strParamName + "\"," +
    //                                     "\"CalibValues\": {" +
    //                                                     "\"Step1Inp\": " + UserEnteredValStep1 + "," +
    //                                                     "\"Step2Inp\": " + UserEnteredValStep2 + " }, " +
    //                                     "\"DevcCalibStatus\": {" +
    //                                                         "\"Step1\": \"" + Step1StatInfo + "\" ," +
    //                                                         "\"Step2\": \"" + CalibStatRHStep2 + "\" ," +
    //                                                         "\"StepStatus\": \"" + TimeOutStat + "\" }, " +
    //                                     "\"CalibTime\": null "
    //                                     "}";

    //             Serial.println("Timeout has occured after executing Humidity Step TWO.Firing TimeOut API");
    //             // If the timeout has occured after the calibration step, then change the current status to TIMEOUT_WAITING_STEP_INPUT and fire the API.                    
    //             FireSaveCalibErrorToServer(strBodyDevcCalibError);

    //         } else {

    //             // The HTTP Post Body is written just above the Timeout conditions.
    //             Serial.println("The HTTP Body for Step TWO for Humidity has been formed.Firing the API:saveCurrentCalibStepResult.Making the hasSensorCalculationsBegun flag false.");
    //             hasSensorCalculationsBegun = false;
                
    //             // Send this Post Body and send it to the Server via HTTPS.
    //             FiresaveCurrentCalibStepResultStat(strBodySaveCalibResult);
                
    //             // Check error status of Humidity.
    //             // Come out of Calibration Mode if Humidity calibration has encountered any error.
    //             if(CalibStatRHStep2 != CALIB_STATUS_OK) {

    //                 Serial.println("Error encountered for Step TWO for Humidity.");
    //             }

    //         }

    //     } else if(CalibStepNum == DEVICE_API_CALIB_STATUS_STEP3) {

    //         // Use the current status for the current step and Old Status from the API for inserting it in the JSON Body.
    //         CalibStatRHStep3 = strCalibResultStat;

    //         // Do not calculate again if timeout has occured.
    //         if((!hasTimeOutOccuredDuringSensorCal) && (!hasTimeOutOccuredAfterSensorCal)) {

    //             if(CalibStatRHStep3 == CALIB_STATUS_OK) {

    //                 // sensor_getParamFromHDC2080(tempVal, humVal);
    //                 if(abs(humVal - UserEnteredValStep3) <= 2) {

    //                     Serial.println("Also Sensor RH Val is within tolerance");
    //                     CalibStatRHStep3 = CALIB_STATUS_OK;
    //                 } else {

    //                     Serial.println("But Sensor RH Val is not within tolerance");
    //                     CalibStatRHStep3 = CALIBVAL_NOT_WITHIN_TOLERANCE;
    //                 }

    //             }

    //         }

    //         // If SPIFFS has encountered any error while writing then send that error as highest priority.
    //         CalibStatRHStep3 = (strSPIFFSStat != CALIB_STATUS_OK) ? strSPIFFSStat : CalibStatRHStep3;

    //         if((CalibStatRHStep3 != CALIB_STATUS_OK) || hasTimeOutOccuredDuringSensorCal || hasTimeOutOccuredAfterSensorCal) {
    //             // Send this ERROR Body Json for timeouts or for any Calibration Error.Check if the last step has 'OK' Status.If not, do not send the PostCalOutput and send the FinalParamCalibStatus as false.

    //             // If timeout has occured during the sensor calculation, then substitute here only and send the JSON body.
    //             CalibStatRHStep3 = (hasTimeOutOccuredDuringSensorCal == true) ? CALIB_TIMEOUT_WAITING_STEP_INPUT : CalibStatRHStep3;

    //             strBodySaveCalibResult = String("{") +
    //                                     "\"DeviceID\": \"" + inMapDeviceInfo[V_DEVICE_ID] + "\"," +
    //                                     "\"DeviceAuth\": \"" + inMapDeviceInfo[V_DEVICE_AUTH] + "\"," +
    //                                     "\"MeasuredParam\": \"" + strParamName + "\"," +
    //                                     "\"CalibValues\": {" +
    //                                                     "\"Step1Inp\": " + UserEnteredValStep1 + "," +
    //                                                     "\"Step2Inp\": " + UserEnteredValStep2 + "," +
    //                                                     "\"Step3Inp\": " + UserEnteredValStep3 + " }, " +
    //                                     "\"DevcCalibStatus\": {" +
    //                                                         "\"Step1\": \"" + Step1StatInfo + "\" ," +
    //                                                         "\"Step2\": \"" + Step2StatInfo + "\" ," +
    //                                                         "\"Step3\": \"" + CalibStatRHStep3 + "\" , " +
    //                                                         "\"AllStepsDone\": true ," +
    //                                                         "\"FinalParamCalibStatus\": false }, " +
    //                                     "\"CalibTime\": null "
    //                                     "}";

    //             if(hasTimeOutOccuredDuringSensorCal) {

    //                 Serial.println("Timeout has occured while executing Humidity Step THREE.Firing TimeOut API");
    //                 // If the timeout has occured during the calibration process, then change the current status to TIMEOUT_WAITING_STEP_INPUT and fire the API.
    //                 FireSaveCalibErrorToServer(strBodySaveCalibResult);                            
                
                
    //             } else if(hasTimeOutOccuredAfterSensorCal) {

    //                 // No need to fire any API, just bring the device out of Calibration Mode thats all.
    //                 Serial.println("Timeout has occured after executing Humidity Step THREE.Bringing Device out of Calibration Mode.");
    //                 MoveDeviceOutOfCalibrationMode();

    //             } else {                    

    //                 // The HTTP Post Body is written just above the Timeout conditions.                
    //                 Serial.println("The HTTP Body for Step THREE failure for Humidity has been formed.Firing the API:saveCurrentCalibStepResult.Making the hasSensorCalculationsBegun flag false.");
    //                 hasSensorCalculationsBegun = false;

    //                 // Send this Post Body and send it to the Server via HTTPS.
    //                 FiresaveCurrentCalibStepResultStat(strBodySaveCalibResult);
                    
    //                 // Check error status of Humidity
    //                 // Come out of Calibration Mode if Humidity calibration has encountered any error.
    //                 Serial.println("Error encountered for Step THREE for Humidity.");

    //             }

    //         } else if(CalibStatRHStep3 == CALIB_STATUS_OK) {
    //             // Check if the last step has 'OK' Status.Only then send the PostCalOutput and send the FinalParamCalibStatus as true.
    //             strBodySaveCalibResult = String("{") +
    //                                     "\"DeviceID\": \"" + inMapDeviceInfo[V_DEVICE_ID] + "\"," +
    //                                     "\"DeviceAuth\": \"" + inMapDeviceInfo[V_DEVICE_AUTH] + "\"," +
    //                                     "\"MeasuredParam\": \"" + strParamName + "\"," +
    //                                     "\"CalibValues\": {" +
    //                                                     "\"Step1Inp\": " + UserEnteredValStep1 + "," +
    //                                                     "\"Step2Inp\": " + UserEnteredValStep2 + "," +
    //                                                     "\"Step3Inp\": " + UserEnteredValStep3 + "," +
    //                                                     "\"PostCalOutput\": " + humVal + " }, " +
    //                                     "\"DevcCalibStatus\": {" +
    //                                                         "\"Step1\": \"" + Step1StatInfo + "\" ," +
    //                                                         "\"Step2\": \"" + Step2StatInfo + "\" ," +
    //                                                         "\"Step3\": \"" + CalibStatRHStep3 + "\" , " +
    //                                                         "\"AllStepsDone\": true ," +
    //                                                         "\"FinalParamCalibStatus\": true }, " +
    //                                     "\"CalibTime\": null "
    //                                     "}";
            
    //             Serial.println("The HTTP Body for Step THREE for Humidity has been formed.Firing the API:saveCurrentCalibStepResult.Making the hasSensorCalculationsBegun flag false.");
    //             hasSensorCalculationsBegun = false;
                
    //             // Send this Post Body and send it to the Server via HTTPS.
    //             FiresaveCurrentCalibStepResultStat(strBodySaveCalibResult);
                
    //         } else {

    //             Serial.println("Please check the Step THREE Status for Humidity");
    //         }
            
    //     } else {

    //         Serial.println("Undefined Step for Humidity Param");
    //     }
        
    // } else if(strParamName == VMP_NO2) {
        
    //     // Do not send any other API while calibration of 2 step gas is going ON.
    //     BlockCaliAPIfor2StepGas = true;
    //     Serial.println("Blocking all APIs for Calibration for getting Max Val of NO2.");

    //     // Retreive the Max Rs value of NO2 only after 5 minutes timeout or fire the API after 30 minute timeout has occured.
    //     if(objNO2StartCalibDelay.isTimeOut()) {

    //         // Retreive the Max Val.
    //         MaxRSValforNO2= objRetrieveMinMaxVal.RetrieveAvgVal(NO2_SENSOR);
    //         Serial.printf("The Max NO2 value encountered is: %0.5f\r\n",MaxRSValforNO2); 

    //         // Also clear all contents of the Array and make the counter back to zero again.
    //         objRetrieveMinMaxVal.ClearContentsOfArray(NO2_SENSOR);

    //         // Timeout of 4 minutes is done, make the BlockCaliAPIfor2StepGas flag as false, so that after saveCurrentCalibStepResult, Calib 
    //         // Func will be executed as usual.
    //         BlockCaliAPIfor2StepGas = false;

    //         // Send the O3 API Body First because if NO2 API is fired First, then O3 won't be executed.
    //         if(CalibStepNum == DEVICE_API_CALIB_STATUS_STEP2) {
    //             // Also simultaneously piggyback for O3 too but the read interval will be less and made as 1 sec.
    //             Step2CalculationForO3(UserEnteredValStep2);
    //         }

    //         if(CalibStepNum == DEVICE_API_CALIB_STATUS_STEP1) {

    //             // Do not calculate again if timeout has occured.
    //             if((!hasTimeOutOccuredDuringSensorCal) && (!hasTimeOutOccuredAfterSensorCal)) {

    //                 // Find out the status which the NO2 has encountered.
    //                 // if(NO2Stat == CALIB_SENSOR_NEGATIVE_VOLTAGE_VAL) {

    //                 //     CalibStatNO2Step1 = CALIB_SENSOR_NEGATIVE_VOLTAGE_VAL;
    //                 //     Serial.println("The Status for NO2 Calibration of first step is:CALIB_SENSOR_NEGATIVE_VOLTAGE_VAL");
    //                 //     // Flush the value once detected.
    //                 //     NO2Stat = "";
    //                 // }
    //                 if(NO2CaliStat == CALIB_SENSOR_NOT_AVAILABLE) {

    //                     CalibStatNO2Step1 = CALIB_SENSOR_NOT_AVAILABLE;
    //                     Serial.println("The Status for NO2 Calibration of first step is:CALIB_SENSOR_NOT_AVAILABLE");
    //                     // Flush the value once detected.
    //                     NO2CaliStat = "";

    //                 } else {

    //                     CalibStatNO2Step1 = CALIB_STATUS_OK;
    //                     Serial.println("The Status for NO2 Calibration of first step is:CALIB_STATUS_OK");
    //                 }

    //             }

    //             if((CalibStatNO2Step1 != CALIB_STATUS_OK) || hasTimeOutOccuredDuringSensorCal || hasTimeOutOccuredAfterSensorCal) {

    //                 // Send this ERROR Body Json for timeouts or for any Calibration Error.Check if the last step has 'OK' Status.

    //                 // If timeout has occured during the sensor calculation, then substitute here only and send the JSON body.This may not happen as ESP can't multitask.But if timeout is fired first after timer of 5 min is done and hasSensorCalculationsBegun is still true
    //                 // Then it may happen.This is rarest of rare case scenario.
    //                 CalibStatNO2Step1 = (hasTimeOutOccuredDuringSensorCal == true) ? CALIB_TIMEOUT_WAITING_STEP_INPUT : CalibStatNO2Step1;

    //                 if(!invokeStepOneAgain) {

    //                     strBodySaveCalibResult = String("{") +
    //                                         "\"DeviceID\": \"" + inMapDeviceInfo[V_DEVICE_ID] + "\"," +
    //                                         "\"DeviceAuth\": \"" + inMapDeviceInfo[V_DEVICE_AUTH] + "\"," +
    //                                         "\"MeasuredParam\": \"" + strParamName + "\"," +
    //                                         "\"CalibValues\": {" +
    //                                                         "\"Step1Inp\": " + UserEnteredValStep1 + " }," +
    //                                         "\"DevcCalibStatus\": {" "\"Step1\": \"" + CalibStatNO2Step1 + "\" }, " +
    //                                         "\"CalibTime\": null "
    //                                         "}";

    //                 } else {

    //                     strBodySaveCalibResult = String("{") +
    //                                             "\"DeviceID\": \"" + inMapDeviceInfo[V_DEVICE_ID] + "\"," +
    //                                             "\"DeviceAuth\": \"" + inMapDeviceInfo[V_DEVICE_AUTH] + "\"," +
    //                                             "\"MeasuredParam\": \"" + strParamName + "\"," +
    //                                             "\"CalibValues\": {" +
    //                                                             "\"Step1Inp\": " + UserEnteredValStep1 + "," +
    //                                                             "\"Step2Inp\": " + inMapCalibrationSensorValInfo[PPM_NO2_REF2] + "," +
    //                                                             "\"Step2RestncVal\": " + inMapCalibrationSensorValInfo[VMP_NO2_REF2] + " }," +
    //                                             "\"DevcCalibStatus\": {" 
    //                                                                 "\"Step1\": \"" + CalibStatNO2Step1 + "\", " +
    //                                                                 "\"Step2\": \"" + Step2StatInfo + "\" ," +
    //                                                                 "\"AllStepsDone\": true ," +
    //                                                                 "\"FinalParamCalibStatus\": false }, " +
    //                                             "\"CalibTime\": null "
    //                                             "}";

    //                     Serial.println("Step ONE is invoked again for NO2 keeping Step TWO intact.Picking appropriate JSON Body for error condition.Making the invokeStepOneAgain flag false.");
    //                     invokeStepOneAgain = false;
    //                 }
                    
    //                 if(hasTimeOutOccuredDuringSensorCal) {

    //                     Serial.println("Timeout has occured while executing NO2 Step ONE.Firing TimeOut API");
    //                     // If the timeout has occured during the calibration process, then change the current status to TIMEOUT_WAITING_STEP_INPUT and fire the API.
    //                     FireSaveCalibErrorToServer(strBodySaveCalibResult);                            
                    
    //                 } else if(hasTimeOutOccuredAfterSensorCal) {

    //                     // No need to fire any API, just bring the device out of Calibration Mode thats all.
    //                     Serial.println("Timeout has occured after executing NO2 Step ONE.Bringing device out of Calibration Mode");
    //                     MoveDeviceOutOfCalibrationMode();

    //                 } else {

    //                     // The HTTP Post Body is written just above the Timeout conditions.
    //                     Serial.println("The HTTP Body for Step ONE for failure for NO2 has been formed.Firing the API:saveCurrentCalibStepResult.Making the hasSensorCalculationsBegun flag false.");
    //                     hasSensorCalculationsBegun = false;
                        
    //                     // Send this Post Body and send it to the Server via HTTPS.
    //                     FiresaveCurrentCalibStepResultStat(strBodySaveCalibResult);
                        
    //                     // Check error status of NO2
    //                     // Come out of Calibration Mode if NO2 calibration has encountered any error.
    //                     Serial.println("Error encountered for Step ONE for NO2.");

    //                 }

    //             } else if(CalibStatNO2Step1 == CALIB_STATUS_OK) {

    //                 // Store it separately in another variable so that it can be used in the next JSON Body.
    //                 UserInputforNO2Step1 = UserEnteredValStep1;
    //                 // Store the FIRST PPM VALUE safely in a Map.Along with two digit precision if its a float.
    //                 inMapCalibrationSensorValInfo[PPM_NO2_REF1] = UserInputforNO2Step1;
    //                 // Save the calculations in SPIFFS.
    //                 writeCalibDoubleValuesToFile(inMapCalibrationSensorValInfo);
    //                 Serial.printf("First PPM Value (%0.2fPM) Entered.\r\n", inMapCalibrationSensorValInfo[PPM_NO2_REF1]);

    //                 // Store it separately in another variable so that it can be used in the next JSON Body.
    //                 MaxRSValforNO2FirstPPM = MaxRSValforNO2;
    //                 // Store the Maximum RS Value encountered safely in a Map for the FIRST PPM VALUE.We are not using pointers like in old firmware,
    //                 // So, we will retain the floating point precision just like in SF in MGD because the Map can only store integer value.
    //                 inMapCalibrationSensorValInfo[VMP_NO2_REF1] = MaxRSValforNO2FirstPPM;
    //                 // Save the calculations in SPIFFS.
    //                 strCalibSensorMapStat = writeCalibDoubleValuesToFile(inMapCalibrationSensorValInfo);
    //                 CheckWriteToCalibrationSensorMapStatus(strCalibSensorMapStat);
    //                 Serial.printf("NO2: RS(%0.2fPPM) %0.5f copied.\r\n", inMapCalibrationSensorValInfo[PPM_NO2_REF1], inMapCalibrationSensorValInfo[VMP_NO2_REF1]);

    //                 // If SPIFFS has encountered any error while writing then send that error as highest priority.
    //                 CalibStatNO2Step1 = (strSPIFFSSensorStat != CALIB_STATUS_OK) ? strSPIFFSSensorStat : CalibStatNO2Step1;

    //                 if((CalibStatNO2Step1 != CALIB_STATUS_OK) && !invokeStepOneAgain) {

    //                     // This is if SPIFFS encounters any error.
    //                     strBodySaveCalibResult = String("{") +
    //                                         "\"DeviceID\": \"" + inMapDeviceInfo[V_DEVICE_ID] + "\"," +
    //                                         "\"DeviceAuth\": \"" + inMapDeviceInfo[V_DEVICE_AUTH] + "\"," +
    //                                         "\"MeasuredParam\": \"" + strParamName + "\"," +
    //                                         "\"CalibValues\": {" +
    //                                                         "\"Step1Inp\": " + UserEnteredValStep1 + " }," +
    //                                         "\"DevcCalibStatus\": {" "\"Step1\": \"" + CalibStatNO2Step1 + "\" }, " +
    //                                         "\"CalibTime\": null "
    //                                         "}";

    //                     Serial.println("SPIFFS error and step not invoked again");

    //                 } else if(!invokeStepOneAgain) {

    //                     // Prepare a JSON Body for Firing the API:saveCurrentCalibStepResult along with the encountered Min RS Value for Calib Status 'OK'.
    //                     strBodySaveCalibResult = String("{") +
    //                                             "\"DeviceID\": \"" + inMapDeviceInfo[V_DEVICE_ID] + "\"," +
    //                                             "\"DeviceAuth\": \"" + inMapDeviceInfo[V_DEVICE_AUTH] + "\"," +
    //                                             "\"MeasuredParam\": \"" + strParamName + "\"," +
    //                                             "\"CalibValues\": {" +
    //                                                             "\"Step1Inp\": " + UserEnteredValStep1 + "," +
    //                                                             "\"Step1RestncVal\": " + MaxRSValforNO2FirstPPM + " }, " +
    //                                             "\"DevcCalibStatus\": {" "\"Step1\": \"" + CalibStatNO2Step1 + "\" }, " +
    //                                             "\"CalibTime\": null "
    //                                             "}";

    //                     Serial.println("step not invoked again");

    //                 } else if((CalibStatNO2Step1 != CALIB_STATUS_OK) && invokeStepOneAgain) {

    //                     // This is if SPIFFS encounters any error during Recalib of Step ONE keeping Step TWO intact.
    //                     strBodySaveCalibResult = String("{") +
    //                                             "\"DeviceID\": \"" + inMapDeviceInfo[V_DEVICE_ID] + "\"," +
    //                                             "\"DeviceAuth\": \"" + inMapDeviceInfo[V_DEVICE_AUTH] + "\"," +
    //                                             "\"MeasuredParam\": \"" + strParamName + "\"," +
    //                                             "\"CalibValues\": {" +
    //                                                             "\"Step1Inp\": " + UserEnteredValStep1 + "," +
    //                                                             "\"Step2Inp\": " + inMapCalibrationSensorValInfo[PPM_NO2_REF2] + "," +
    //                                                             "\"Step2RestncVal\": " + inMapCalibrationSensorValInfo[VMP_NO2_REF2] + " }," +
    //                                             "\"DevcCalibStatus\": {" 
    //                                                                 "\"Step1\": \"" + CalibStatNO2Step1 + "\", " +
    //                                                                 "\"Step2\": \"" + Step2StatInfo + "\" ," +
    //                                                                 "\"AllStepsDone\": true ," +
    //                                                                 "\"FinalParamCalibStatus\": false }, " +
    //                                             "\"CalibTime\": null "
    //                                             "}";

    //                     Serial.println("SPIFFS error and step invoked again");

    //                 } else if(invokeStepOneAgain) {
    //                     // This JSON Body is fired when Step ONE is invoked again keeping Step TWO Intact.Hence, we need to recalculate PPM again as Step TWO is done previously.
    //                     // Immediately calculate the NO2 Final PPM value and insert that in JSON Body too.Retreive the current RS value too.
    //                     CurrentNO2RsValComp= getCurrentNO2Rs(CurrentNO2RsVal);
    //                     // sensor_getParamFromHDC2080(HDCTempVal, HDCHumVal);
    //                     NO2calRecalibPPMVal = NO2_calculatePPM(CurrentNO2RsValComp, HDCTempVal, HDCHumVal);
    //                     // Prepare a JSON Body for Firing the API:saveCurrentCalibStepResult along with the encountered Min RS Value for Calib Status 'OK'.
    //                     strBodySaveCalibResult = String("{") +
    //                                             "\"DeviceID\": \"" + inMapDeviceInfo[V_DEVICE_ID] + "\"," +
    //                                             "\"DeviceAuth\": \"" + inMapDeviceInfo[V_DEVICE_AUTH] + "\"," +
    //                                             "\"MeasuredParam\": \"" + strParamName + "\"," +
    //                                             "\"CalibValues\": {" +
    //                                                             "\"Step1Inp\": " + UserEnteredValStep1 + "," +
    //                                                             "\"Step1RestncVal\": " + inMapCalibrationSensorValInfo[VMP_NO2_REF1] + "," +
    //                                                             "\"Step2Inp\": " + inMapCalibrationSensorValInfo[PPM_NO2_REF2] + "," +
    //                                                             "\"Step2RestncVal\": " + inMapCalibrationSensorValInfo[VMP_NO2_REF2] + "," +
    //                                                             "\"PostCalOutput\": " + NO2calRecalibPPMVal + " }, " +
    //                                             "\"DevcCalibStatus\": {" +
    //                                                                 "\"Step1\": \"" + CalibStatNO2Step1 + "\" ," +
    //                                                                 "\"Step2\": \"" + Step2StatInfo + "\" ," +
    //                                                                 "\"AllStepsDone\": true ," +
    //                                                                 "\"FinalParamCalibStatus\": true }, " +
    //                                             "\"CalibTime\": null "
    //                                             "}";                      

    //                     Serial.println("Recalibrated Step ONE again for NO2.Sending all final calculations back again to server.Making invokeStepOneAgain flag false too.");
    //                 }       
                                    
    //                 Serial.println("The HTTP Body for Step ONE for NO2 has been formed.Firing the API:saveCurrentCalibStepResult.Making the hasSensorCalculationsBegun flag false.");
    //                 hasSensorCalculationsBegun = false;
    //                 invokeStepOneAgain = false;

    //                 // Send this Post Body and send it to the Server via HTTPS.
    //                 FiresaveCurrentCalibStepResultStat(strBodySaveCalibResult);
                    
    //             } else {

    //                 Serial.println("Please check the Step ONE Status for NO2");
    //             }
                
    //         } else if((CalibStepNum == DEVICE_API_CALIB_STATUS_STEP2) && (isAckforcalibSent)) { // Flag isAckforcalibSent is added here because if device goes out of Calib Mode, then all the flags become false, so 
    //                                                                                             // The next statement ie, else if and calculation of NO2 will be blocked because isAckforcalibSent flag is false. If this is not done, then 
    //                                                                                             // Unnecessary execution of the average NO2 reading will be done, even if device has come out of Calib Mode due to Timeout.

    //             float NO2RsFirst = inMapCalibrationSensorValInfo[VMP_NO2_REF1];

    //             // Do not calculate again if timeout has occured.
    //             if((!hasTimeOutOccuredDuringSensorCal) && (!hasTimeOutOccuredAfterSensorCal)) {

    //                 // Find out the status which the NO2 has encountered.
    //                 // if(NO2Stat == CALIB_SENSOR_NEGATIVE_VOLTAGE_VAL) {

    //                 //     CalibStatNO2Step2 = CALIB_SENSOR_NEGATIVE_VOLTAGE_VAL;
    //                 //     Serial.println("The Status for NO2 Calibration of Second step is:CALIB_SENSOR_NEGATIVE_VOLTAGE_VAL");
    //                 //     // Flush the value once detected.
    //                 //     NO2Stat = "";
    //                 // }
    //                 if(NO2CaliStat == CALIB_SENSOR_NOT_AVAILABLE) {

    //                     CalibStatNO2Step2 = CALIB_SENSOR_NOT_AVAILABLE;
    //                     Serial.println("The Status for NO2 Calibration of Second step is:CALIB_SENSOR_NOT_AVAILABLE");
    //                     // Flush the value once detected.
    //                     NO2CaliStat = "";

    //                 } else {

    //                     CalibStatNO2Step2 = CALIB_STATUS_OK;
    //                     Serial.println("The Status for NO2 Calibration of Second step is:CALIB_STATUS_OK");
    //                 }

    //             }

    //             if((CalibStatNO2Step2 != CALIB_STATUS_OK) || hasTimeOutOccuredDuringSensorCal || hasTimeOutOccuredAfterSensorCal) {

    //                 // Send this ERROR Body Json for timeouts or for any Calibration Error.Check if the last step has 'OK' Status.If not, do not send the PostCalOutput and send the FinalParamCalibStatus as false.

    //                 // If timeout has occured during the sensor calculation, then substitute here only and send the JSON body.This may not happen as ESP can't multitask.But if timeout is fired first after timer of 5 min is done and hasSensorCalculationsBegun is still true
    //                 // Then it may happen.This is rarest of rare case scenario.
    //                 CalibStatNO2Step2 = (hasTimeOutOccuredDuringSensorCal == true) ? CALIB_TIMEOUT_WAITING_STEP_INPUT : CalibStatNO2Step2;

    //                 strBodySaveCalibResult = String("{") +
    //                                         "\"DeviceID\": \"" + inMapDeviceInfo[V_DEVICE_ID] + "\"," +
    //                                         "\"DeviceAuth\": \"" + inMapDeviceInfo[V_DEVICE_AUTH] + "\"," +
    //                                         "\"MeasuredParam\": \"" + strParamName + "\"," +
    //                                         "\"CalibValues\": {" +
    //                                                         "\"Step1Inp\": " + UserEnteredValStep1 + "," +
    //                                                         "\"Step1RestncVal\": " + NO2RsFirst + "," +
    //                                                         "\"Step2Inp\": " + UserEnteredValStep2 + " }," +
    //                                         "\"DevcCalibStatus\": {" +
    //                                                             "\"Step1\": \"" + Step1StatInfo + "\" ," +
    //                                                             "\"Step2\": \"" + CalibStatNO2Step2 + "\" ," +
    //                                                             "\"AllStepsDone\": true ," +
    //                                                             "\"FinalParamCalibStatus\": false }, " +
    //                                         "\"CalibTime\": null "
    //                                         "}";
            
    //                 if(hasTimeOutOccuredDuringSensorCal) {

    //                      Serial.println("Timeout has occured while executing NO2 Step TWO.Firing TimeOut API");
    //                     // If the timeout has occured during the calibration process, then change the current status to TIMEOUT_WAITING_STEP_INPUT and fire the API.
    //                     FireSaveCalibErrorToServer(strBodySaveCalibResult);                            
                    
    //                 } else if(hasTimeOutOccuredAfterSensorCal) {

    //                     // Since after TIMEOUT occurs, O3 function is executed first so in that Step2 hasTimeOutOccuredAfterSensorCal condition,
    //                     // the device comes out of Calibration Mode and hence this part is not executed again.
    //                     Serial.println("Timeout has occured after executing NO2 Step TWO.Moving Device out of Calibration Mode.");
    //                     MoveDeviceOutOfCalibrationMode();

    //                 } else {

    //                     // The HTTP Post Body is written just above the Timeout conditions.
    //                     Serial.println("The HTTP Body for Step TWO failure for NO2 has been formed.Firing the API:saveCurrentCalibStepResult.Making the hasSensorCalculationsBegun flag false.");
    //                     hasSensorCalculationsBegun = false;

    //                     // Send this Post Body and send it to the Server via HTTPS.
    //                     FiresaveCurrentCalibStepResultStat(strBodySaveCalibResult);
                        
    //                     // Check error status of NO2
    //                     // Come out of Calibration Mode if NO2 calibration has encountered any error.
    //                     Serial.println("Error encountered for Step TWO for NO2.");

    //                 }

    //             } else if(CalibStatNO2Step2 == CALIB_STATUS_OK) {

    //                 // Store it separately in another variable so that it can be used in the next JSON Body.
    //                 UserInputforNO2Step2 = UserEnteredValStep2;
    //                 // Store the SECOND PPM VALUE safely in a Map.
    //                 inMapCalibrationSensorValInfo[PPM_NO2_REF2] = UserInputforNO2Step2;
    //                 // Save the calculations in SPIFFS.
    //                 writeCalibDoubleValuesToFile(inMapCalibrationSensorValInfo);
    //                 Serial.printf("Second PPM Value (%0.2fPPM) Entered.\r\n", inMapCalibrationSensorValInfo[PPM_NO2_REF2]);

    //                 // Store it separately in another variable so that it can be used in the next JSON Body.
    //                 MaxRSValforNO2SecondPPM = MaxRSValforNO2;
    //                 // Store the Maximum RS Value encountered safely in a Map for the SECOND PPM VALUE.We are not using pointers like in old firmware,
    //                 // So, we will retain the floating point precision just like in SF in MGD because the Map can only store integer value.
    //                 inMapCalibrationSensorValInfo[VMP_NO2_REF2] = MaxRSValforNO2SecondPPM;
    //                 // Save the calculations in SPIFFS.
    //                 strCalibSensorMapStat = writeCalibDoubleValuesToFile(inMapCalibrationSensorValInfo);
    //                 CheckWriteToCalibrationSensorMapStatus(strCalibSensorMapStat);
    //                 Serial.printf("NO2: RS(%0.2fPPM) %0.5f copied.\r\n", inMapCalibrationSensorValInfo[PPM_NO2_REF2], inMapCalibrationSensorValInfo[VMP_NO2_REF2]);

    //                 // Immediately calculate the NO2 Final PPM value and insert that in JSON Body too.Retreive the current RS value too.
    //                 CurrentNO2RsValComp= getCurrentNO2Rs(CurrentNO2RsVal);
    //                 // sensor_getParamFromHDC2080(HDCTempVal, HDCHumVal);
    //                 NO2calculatedPPMVal = NO2_calculatePPM(CurrentNO2RsValComp, HDCTempVal, HDCHumVal);

    //                 // If SPIFFS has encountered any error while writing then send that error as highest priority.
    //                 CalibStatNO2Step2 = (strSPIFFSSensorStat != CALIB_STATUS_OK) ? strSPIFFSSensorStat : CalibStatNO2Step2;

    //                 if(CalibStatNO2Step2 != CALIB_STATUS_OK) {

    //                     strBodySaveCalibResult = String("{") +
    //                                         "\"DeviceID\": \"" + inMapDeviceInfo[V_DEVICE_ID] + "\"," +
    //                                         "\"DeviceAuth\": \"" + inMapDeviceInfo[V_DEVICE_AUTH] + "\"," +
    //                                         "\"MeasuredParam\": \"" + strParamName + "\"," +
    //                                         "\"CalibValues\": {" +
    //                                                         "\"Step1Inp\": " + UserEnteredValStep1 + "," +
    //                                                         "\"Step1RestncVal\": " + NO2RsFirst + "," +
    //                                                         "\"Step2Inp\": " + UserEnteredValStep2 + " }," +
    //                                         "\"DevcCalibStatus\": {" +
    //                                                             "\"Step1\": \"" + Step1StatInfo + "\" ," +
    //                                                             "\"Step2\": \"" + CalibStatNO2Step2 + "\" ," +
    //                                                             "\"AllStepsDone\": true ," +
    //                                                             "\"FinalParamCalibStatus\": false }, " +
    //                                         "\"CalibTime\": null "
    //                                         "}";

    //                     Serial.println("The HTTP Body for Step TWO for NO2(SPIFFS ERROR) has been formed.Firing the API:saveCurrentCalibStepResult.Making the hasSensorCalculationsBegun flag false.");

    //                 } else {

    //                     // Prepare a JSON Body for Firing the API:saveCurrentCalibStepResult along with the encountered Min RS Value for Calib Status 'OK'.
    //                     strBodySaveCalibResult = String("{") +
    //                                             "\"DeviceID\": \"" + inMapDeviceInfo[V_DEVICE_ID] + "\"," +
    //                                             "\"DeviceAuth\": \"" + inMapDeviceInfo[V_DEVICE_AUTH] + "\"," +
    //                                             "\"MeasuredParam\": \"" + strParamName + "\"," +
    //                                             "\"CalibValues\": {" +
    //                                                             "\"Step1Inp\": " + UserEnteredValStep1 + "," +
    //                                                             "\"Step1RestncVal\": " + NO2RsFirst + "," +
    //                                                             "\"Step2Inp\": " + UserEnteredValStep2 + "," +
    //                                                             "\"Step2RestncVal\": " + MaxRSValforNO2SecondPPM + "," +
    //                                                             "\"PostCalOutput\": " + NO2calculatedPPMVal + " }, " +
    //                                             "\"DevcCalibStatus\": {" +
    //                                                                 "\"Step1\": \"" + Step1StatInfo + "\" ," +
    //                                                                 "\"Step2\": \"" + CalibStatNO2Step2 + "\" ," +
    //                                                                 "\"AllStepsDone\": true ," +
    //                                                                 "\"FinalParamCalibStatus\": true }, " +
    //                                             "\"CalibTime\": null "
    //                                             "}";

    //                     Serial.println("The HTTP Body for Step TWO for NO2 has been formed.Firing the API:saveCurrentCalibStepResult.Making the hasSensorCalculationsBegun flag false.");
    //                 }
                                    
    //                 hasSensorCalculationsBegun = false;
                    
    //                 // Send this Post Body and send it to the Server via HTTPS.
    //                 FiresaveCurrentCalibStepResultStat(strBodySaveCalibResult);

    //             } else {

    //                 Serial.println("Please check the Step TWO Status for NO2");
    //             }

    //         } else {

    //             Serial.println("Undefined Step for NO2 Param");
    //         }                            

    //     } else if(objNO2WaitCalibDelay.isTimeOut()) {

    //         Serial.println("3 minutes are done, starting to store NO2 values");
    //         if(objNO2ReadDelay.isTimeOut()) {

    //             objNO2ReadDelay.setDelay(NO2_READ_DELAY);
    //             // If 4 minutes are not done keep on executing the below func to get the Average Max RS Value for NO2.
    //             CalculateMaxAvgRSforNO2();
    //         }            
    //         if(CalibStepNum == DEVICE_API_CALIB_STATUS_STEP2) {
    //             // Also simultaneously piggyback for O3 too but the read interval will be less and made as 1 sec.
    //             Step2CalculationForO3(UserEnteredValStep2);
    //         }            
    //     }
    
    // } else if((strParamName == VMP_CO) || (strParamName == VMP_O3) || (strParamName == VMP_H2S) || (strParamName == VMP_SO2)) {

    //     // Perform a combined calibration for the above 4 gases in zero air.
    //     if(CalibStepNum == DEVICE_API_CALIB_STATUS_STEP1) {

    //         /******************************************************************************************/
            
    //         // Performing First Average calculation of CO.
    //         // Do not send any other API while calibration of 2 step gas is going ON.
    //         MeasuredZeroAirParam = VMP_CO;
    //         BlockCaliAPIfor2StepGas = true;
    //         Serial.println("Blocking all APIs for Calibration for getting Average Voltage Val of CO for Zero Air Gas Step ONE.");

    //         // Retreive the Max Voltage value of CO only after 4 minutes timeout or fire the API after 1 hour timeout has occured.
    //         if(objCOStartCalibDelay.isTimeOut() && isAckforcalibSent) { // Flag isAckforcalibSent is added here because if device goes out of Calib Mode, then all the flags become false, so 
    //                                                                     // Calculation of CO will be blocked because isAckforcalibSent flag is false. If this is not done, then 
    //                                                                     // Unnecessary execution of the average CO reading will be done, even if device has come out of Calib Mode due to Timeout which is very risky as all array values are cleared.
    //                                                                     // We were getting 'nan' as average was division by zero beacuse all array values were cleared.Also do not use isDevcinCalibrationMode for the same purpose as after flag becomes true on device going into Calib Mode,
    //                                                                     // The execution began again of CO and as all array values were cleared, were geting nan again.

    //             if((!hasTimeOutOccuredDuringSensorCal) && (!hasTimeOutOccuredAfterSensorCal)) {
    //                 // Retreive the Average Val.
    //                 referenceVoltageCO = objRetrieveMinMaxVal.RetrieveAvgVal(CO_SENSOR);
    //                 newRefVoltCO = referenceVoltageCO;
    //                 Serial.printf("The Average CO Voltage value encountered is: %0.5f\r\n",newRefVoltCO); 

    //                 // Also clear all contents of the Array and make the counter back to zero again.
    //                 objRetrieveMinMaxVal.ClearContentsOfArray(CO_SENSOR);

    //                 // Timeout of 4 minutes is done, make the BlockCaliAPIfor2StepGas flag as false, so that after saveCurrentCalibStepResult, Calib 
    //                 // Func will be executed as usual.
    //                 BlockCaliAPIfor2StepGas = false;

    //                 // Store it separately in another variable so that it can be used in the next JSON Body.
    //                 Serial.printf("New Voltage(%0.2fPPM) @ 20dC & 50%%: %0.3f\r\n", PPM_CO_REF1, newRefVoltCO);
    //                 mapCalibrationSensorValueInfo[VMP_CO_REF1] = newRefVoltCO;
    //                 // Save the calculations in SPIFFS.
    //                 strCalibSensorMapStat = writeCalibDoubleValuesToFile(mapCalibrationSensorValueInfo);
    //                 CheckWriteToCalibrationSensorMapStatus(strCalibSensorMapStat);

    //                 // Find out the status which the CO has encountered.
    //                 if(COStat == CALIB_SENSOR_NEGATIVE_VOLTAGE_VAL) {

    //                     CalibStatCOStep1 = CALIB_SENSOR_NEGATIVE_VOLTAGE_VAL;
    //                     Serial.println("The Status for CO Calibration of First step is:CALIB_SENSOR_NEGATIVE_VOLTAGE_VAL");
    //                     // Flush the value once detected.
    //                     COStat = "";

    //                 } else if(COCaliStat == CALIB_SENSOR_NOT_AVAILABLE) {

    //                     CalibStatCOStep1 = CALIB_SENSOR_NOT_AVAILABLE;
    //                     Serial.println("The Status for CO Calibration of First step is:CALIB_SENSOR_NOT_AVAILABLE");
    //                     // Flush the value once detected.
    //                     COCaliStat = "";

    //                 } else {

    //                     CalibStatCOStep1 = CALIB_STATUS_OK;
    //                     Serial.println("The Status for CO Calibration of First step is:CALIB_STATUS_OK");
    //                 }

    //                  // If SPIFFS has encountered any error while writing then send that error as highest priority.
    //                 CalibStatCOStep1 = (strSPIFFSSensorStat != CALIB_STATUS_OK) ? strSPIFFSSensorStat : CalibStatCOStep1;

    //                 // Now send the Measured Param Name, Status and voltage retreived to a common JSON Body for all four gases.
    //                 PrepareJsonBodyForZeroAirGasesStepONE(MeasuredZeroAirParam, strServerParamName, Step1ServerStatInfo, newRefVoltCO, CalibStatCOStep1);

    //             } else if((hasTimeOutOccuredDuringSensorCal) || (hasTimeOutOccuredAfterSensorCal)) {

    //                 Serial.println("Timeout has occured for Step ONE of CO gas may be between the step ONE or after after step ONE");
    //                 // Fire an API common to all four Zero Air gases
    //                 PrepareJsonBodyForZeroAirGasesStepONE(MeasuredZeroAirParam, strServerParamName, Step1ServerStatInfo, newRefVoltCO, CalibStatCOStep1);
    //             }

    //         } else if(objCOWaitCalibDelay.isTimeOut()) {

    //             Serial.println("3 minutes are done, starting to store CO values");
    //             if(objCOCaliReadDelay.isTimeOut()) {
                    
    //                 objCOCaliReadDelay.setDelay(CO_READ_DELAY);
    //                 // If 4 minutes are not done keep on executing the below func to get the Avg Voltage for CO.
    //                 CalculateMaxAvgVoltageOfCO();

    //             }
                
    //         }

    //         // Do not send any other API while calibration of 2 step gas is going ON.
    //         MeasuredZeroAirParam = VMP_O3;
    //         BlockCaliAPIfor2StepGas = true;
    //         Serial.println("Blocking all APIs for Calibration for getting Average Voltage Val of O3 for Zero Air Gas Step ONE.");

    //         // Retreive the Average Voltage value of O3 only after 4 minutes timeout or fire the API after 1 hour timeout has occured.
    //         if(objO3StartCalibDelay.isTimeOut() && isAckforcalibSent) {

    //             if((!hasTimeOutOccuredDuringSensorCal) && (!hasTimeOutOccuredAfterSensorCal)) {
    //                 // Retreive the Average Val.
    //                 referenceVoltO3= objRetrieveMinMaxVal.RetrieveAvgVal(O3_SENSOR);
    //                 newRefVoltO3 = referenceVoltO3;
    //                 Serial.printf("The Average O3 Voltage value encountered is: %0.5f\r\n",newRefVoltO3); 

    //                 // Also clear all contents of the Array and make the counter back to zero again.
    //                 objRetrieveMinMaxVal.ClearContentsOfArray(O3_SENSOR);

    //                 // Timeout of 4 minutes is done, make the BlockCaliAPIfor2StepGas flag as false, so that after saveCurrentCalibStepResult, Calib 
    //                 // Func will be executed as usual.
    //                 BlockCaliAPIfor2StepGas = false;

    //                 Serial.printf("New Voltage(%0.2fPPM) @ 20dC: %0.5f\r\n", PPM_O3_REF1, newRefVoltO3); 
    //                 mapCalibrationSensorValueInfo[VMP_O3_REF1] = newRefVoltO3;
    //                 // Save the calculations in SPIFFS.
    //                 strCalibSensorMapStat = writeCalibDoubleValuesToFile(mapCalibrationSensorValueInfo);
    //                 CheckWriteToCalibrationSensorMapStatus(strCalibSensorMapStat); 

    //                 // Find out the status which the CO has encountered.
    //                 if(O3Stat == CALIB_SENSOR_NEGATIVE_VOLTAGE_VAL) {

    //                     CalibStatO3Step1 = CALIB_SENSOR_NEGATIVE_VOLTAGE_VAL;
    //                     Serial.println("The Status for O3 Calibration of First step is:CALIB_SENSOR_NEGATIVE_VOLTAGE_VAL");
    //                     // Flush the value once detected.
    //                     O3Stat = "";

    //                 } else if(O3CaliStat == CALIB_SENSOR_NOT_AVAILABLE) {

    //                     CalibStatO3Step1 = CALIB_SENSOR_NOT_AVAILABLE;
    //                     Serial.println("The Status for O3 Calibration of First step is:CALIB_SENSOR_NOT_AVAILABLE");
    //                     // Flush the value once detected.
    //                     O3CaliStat = "";

    //                 } else {

    //                     CalibStatO3Step1 = CALIB_STATUS_OK;
    //                     Serial.println("The Status for O3 Calibration of First step is:CALIB_STATUS_OK");
    //                 }

    //                 // If SPIFFS has encountered any error while writing then send that error as highest priority.
    //                 CalibStatO3Step1 = (strSPIFFSSensorStat != CALIB_STATUS_OK) ? strSPIFFSSensorStat : CalibStatO3Step1;

    //                 // Now send the Measured Param Name, Status and voltage retreived to a common JSON Body for all four gases.
    //                 PrepareJsonBodyForZeroAirGasesStepONE(MeasuredZeroAirParam, strServerParamName, Step1ServerStatInfo, newRefVoltO3, CalibStatO3Step1);

    //             } else if((hasTimeOutOccuredDuringSensorCal) || (hasTimeOutOccuredAfterSensorCal)) {

    //                 Serial.println("Timeout has occured for Step ONE of O3 gas may be between the step ONE or after after step ONE");
    //                 // Fire an API common to all four Zero Air gases
    //                 PrepareJsonBodyForZeroAirGasesStepONE(MeasuredZeroAirParam, strServerParamName, Step1ServerStatInfo, newRefVoltO3, CalibStatO3Step1);
    //             }

    //         } else if(objO3WaitCalibDelay.isTimeOut()) {

    //             Serial.println("3 minutes are done, starting to store O3 values");
    //             if(objO3CaliReadDelay.isTimeOut()) {
                    
    //                 objO3CaliReadDelay.setDelay(O3_READ_DELAY);
    //                 // If 4 minutes are not done keep on executing the below func to get the Avg Voltage for O3.
    //                 CalculateMinAvgVoltageOfO3();

    //             }
                
    //         }

    //         // Do not send any other API while calibration of 2 step gas is going ON.
    //         MeasuredZeroAirParam = VMP_H2S;
    //         BlockCaliAPIfor2StepGas = true;
    //         Serial.println("Blocking all APIs for Calibration for getting Average Voltage Val of H2S for Zero Air Gas Step ONE.");

    //         // Retreive the Max Voltage value of H2S only after 4 minutes timeout or fire the API after 1 hour timeout has occured.
    //         if(objH2SStartCalibDelay.isTimeOut() && isAckforcalibSent) {

    //             if((!hasTimeOutOccuredDuringSensorCal) && (!hasTimeOutOccuredAfterSensorCal)) {
    //                 // Retreive the Average Val.
    //                 referenceVoltH2S= objRetrieveMinMaxVal.RetrieveAvgVal(H2S_SENSOR);
    //                 newRefVoltH2S = referenceVoltH2S;
    //                 Serial.printf("The Average H2S Voltage value encountered is: %0.5f\r\n",newRefVoltH2S); 

    //                 // Also clear all contents of the Array and make the counter back to zero again.
    //                 objRetrieveMinMaxVal.ClearContentsOfArray(H2S_SENSOR);

    //                 // Timeout of 4 minutes is done, make the BlockCaliAPIfor2StepGas flag as false, so that after saveCurrentCalibStepResult, Calib 
    //                 // Func will be executed as usual.
    //                 BlockCaliAPIfor2StepGas = false;

    //                 Serial.printf("New Voltage(%0.2fPPM) @ 20dC: %0.5f\r\n", PPM_H2S_REF1, newRefVoltH2S);
    //                 mapCalibrationSensorValueInfo[VMP_H2S_REF1] = newRefVoltH2S;
    //                 // Save the calculations in SPIFFS.
    //                 strCalibSensorMapStat = writeCalibDoubleValuesToFile(mapCalibrationSensorValueInfo);
    //                 CheckWriteToCalibrationSensorMapStatus(strCalibSensorMapStat);

    //                 // Find out the status which the CO has encountered.
    //                 if(H2SStat == CALIB_SENSOR_NEGATIVE_VOLTAGE_VAL) {

    //                     CalibStatH2SStep1 = CALIB_SENSOR_NEGATIVE_VOLTAGE_VAL;
    //                     Serial.println("The Status for H2S Calibration of First step is:CALIB_SENSOR_NEGATIVE_VOLTAGE_VAL");
    //                     // Flush the value once detected.
    //                     H2SStat = "";

    //                 } else if(H2SCaliStat == CALIB_SENSOR_NOT_AVAILABLE) {

    //                     CalibStatH2SStep1 = CALIB_SENSOR_NOT_AVAILABLE;
    //                     Serial.println("The Status for H2S Calibration of First step is:CALIB_SENSOR_NOT_AVAILABLE");
    //                     // Flush the value once detected.
    //                     H2SCaliStat = "";

    //                 } else {

    //                     CalibStatH2SStep1 = CALIB_STATUS_OK;
    //                     Serial.println("The Status for H2S Calibration of First step is:CALIB_STATUS_OK");
    //                 }

    //                 // If SPIFFS has encountered any error while writing then send that error as highest priority.
    //                 CalibStatH2SStep1 = (strSPIFFSSensorStat != CALIB_STATUS_OK) ? strSPIFFSSensorStat : CalibStatH2SStep1;

    //                 // Now send the Measured Param Name, Status and voltage retreived to a common JSON Body for all four gases.
    //                 PrepareJsonBodyForZeroAirGasesStepONE(MeasuredZeroAirParam, strServerParamName, Step1ServerStatInfo, newRefVoltH2S, CalibStatH2SStep1);

    //             } else if((hasTimeOutOccuredDuringSensorCal) || (hasTimeOutOccuredAfterSensorCal)) {

    //                 Serial.println("Timeout has occured for Step ONE of H2S gas may be between the step ONE or after after step ONE");
    //                 // Fire an API common to all four Zero Air gases.
    //                 PrepareJsonBodyForZeroAirGasesStepONE(MeasuredZeroAirParam, strServerParamName, Step1ServerStatInfo, newRefVoltH2S, CalibStatH2SStep1);
    //             }

    //         } else if(objH2SWaitCalibDelay.isTimeOut()) {

    //             Serial.println("3 minutes are done, starting to store H2S values");
    //             if(objH2SCaliReadDelay.isTimeOut()) {
                    
    //                 objH2SCaliReadDelay.setDelay(H2S_READ_DELAY);
    //                 // If 4 minutes are not done keep on executing the below func to get the Avg Voltage for H2S.
    //                 CalculateMaxAvgVoltageOfH2S();

    //             }
                
    //         }

    //         // Do not send any other API while calibration of 2 step gas is going ON.
    //         MeasuredZeroAirParam = VMP_SO2;
    //         BlockCaliAPIfor2StepGas = true;
    //         Serial.println("Blocking all APIs for Calibration for getting Average Voltage Val of SO2 for Zero Air Gas Step ONE.");

    //         // Retreive the Average Voltage value of SO2 only after 4 minutes timeout or fire the API after 1 hour timeout has occured.
    //         if(objSO2StartCalibDelay.isTimeOut() && isAckforcalibSent) {

    //             if((!hasTimeOutOccuredDuringSensorCal) && (!hasTimeOutOccuredAfterSensorCal)) {
    //                 // Retreive the Average Val.
    //                 referenceVoltSO2= objRetrieveMinMaxVal.RetrieveAvgVal(SO2_SENSOR);
    //                 newRefVoltSO2 = referenceVoltSO2;
    //                 Serial.printf("The Average SO2 Voltage value encountered is: %0.5f\r\n",newRefVoltSO2); 

    //                 // Also clear all contents of the Array and make the counter back to zero again.
    //                 objRetrieveMinMaxVal.ClearContentsOfArray(SO2_SENSOR);

    //                 // Timeout of 4 minutes is done, make the BlockCaliAPIfor2StepGas flag as false, so that after saveCurrentCalibStepResult, Calib 
    //                 // Func will be executed as usual.
    //                 BlockCaliAPIfor2StepGas = false;

    //                 Serial.printf("New Voltage(%0.2fPPM) @ 20dC: %0.5f\r\n", PPM_SO2_REF1, newRefVoltSO2);
    //                 mapCalibrationSensorValueInfo[VMP_SO2_REF1] = newRefVoltSO2;
    //                 // Save the calculations in SPIFFS.
    //                 strCalibSensorMapStat = writeCalibDoubleValuesToFile(mapCalibrationSensorValueInfo);
    //                 CheckWriteToCalibrationSensorMapStatus(strCalibSensorMapStat);

    //                 // Find out the status which the SO2 has encountered.
    //                 if(SO2Stat == CALIB_SENSOR_NEGATIVE_VOLTAGE_VAL) {

    //                     CalibStatSO2Step1 = CALIB_SENSOR_NEGATIVE_VOLTAGE_VAL;
    //                     Serial.println("The Status for SO2 Calibration of First step is:CALIB_SENSOR_NEGATIVE_VOLTAGE_VAL");
    //                     // Flush the value once detected.
    //                     SO2Stat = "";

    //                 } else if(SO2CaliStat == CALIB_SENSOR_NOT_AVAILABLE) {

    //                     CalibStatSO2Step1 = CALIB_SENSOR_NOT_AVAILABLE;
    //                     Serial.println("The Status for SO2 Calibration of First step is:CALIB_SENSOR_NOT_AVAILABLE");
    //                     // Flush the value once detected.
    //                     SO2CaliStat = "";

    //                 } else {

    //                     CalibStatSO2Step1 = CALIB_STATUS_OK;
    //                     Serial.println("The Status for SO2 Calibration of First step is:CALIB_STATUS_OK");
    //                 }

    //                 // If SPIFFS has encountered any error while writing then send that error as highest priority.
    //                 CalibStatSO2Step1 = (strSPIFFSSensorStat != CALIB_STATUS_OK) ? strSPIFFSSensorStat : CalibStatSO2Step1;

    //                 // Now send the Measured Param Name, Status and voltage retreived to a common JSON Body for all four gases.
    //                 PrepareJsonBodyForZeroAirGasesStepONE(MeasuredZeroAirParam, strServerParamName, Step1ServerStatInfo, newRefVoltSO2, CalibStatSO2Step1);

    //                 // The invokeStepOneAgain flag is made false here itself,as all the values of the Zero Air Gas are executed one behind the another.So, even
    //                 // If there is an error/timeout and the device comes out of Calib Mode of any reason, still each and every function of Zero Air Gas needs to be executed one behind the another
    //                 // Although there is an error.So until all the execution of all 4 gases is not done, the invokeStepOneAgain is not made false until then.For NO2, the case is different as no other
    //                 // Function is executed one after the other.So, the invokeStepOneAgain flag is made false immediately after execution for NO2.
    //                 Serial.println("Making invokeStepOneAgain flag false again if triggered");
    //                 invokeStepOneAgain = false;

    //             } else if((hasTimeOutOccuredDuringSensorCal) || (hasTimeOutOccuredAfterSensorCal)) {

    //                 Serial.println("Timeout has occured for Step ONE of SO2 gas may be between the step ONE or after after step ONE");
    //                 // Fire an API common to all four Zero Air gases
    //                 PrepareJsonBodyForZeroAirGasesStepONE(MeasuredZeroAirParam, strServerParamName, Step1ServerStatInfo, newRefVoltSO2, CalibStatSO2Step1);
    //             }

    //         } else if(objSO2WaitCalibDelay.isTimeOut()) {

    //             Serial.println("3 minutes are done, starting to store SO2 values");
    //             if(objSO2CaliReadDelay.isTimeOut()) {
                    
    //                 objSO2CaliReadDelay.setDelay(SO2_READ_DELAY);
    //                 // If 4 minutes are not done keep on executing the below func to get the Avg Voltage for SO2.
    //                 CalculateMaxAvgVoltageOfSO2();

    //             }
                
    //         }

    //     } else if(CalibStepNum == DEVICE_API_CALIB_STATUS_STEP2) {

    //         if(strParamName == VMP_CO) {

    //             // Do not send any other API while calibration of 2 step gas is going ON.
    //             BlockCaliAPIfor2StepGas = true;
    //             Serial.println("Blocking all APIs for Calibration for getting Max Voltage Val of CO for Zero Air Gas Step TWO.");

    //             // Retreive the Max Voltage value of CO only after 4 minutes timeout or fire the API after 1 hour timeout has occured.
    //             if(objCOStartCalibDelay.isTimeOut()) {

    //                 if((!hasTimeOutOccuredDuringSensorCal) && (!hasTimeOutOccuredAfterSensorCal)) {
    //                     // Retreive the Max Val.
    //                     MaxCOVoltageStep2= objRetrieveMinMaxVal.RetrieveAvgVal(CO_SENSOR);
    //                     Serial.printf("The Max CO Voltage value encountered is: %0.5f\r\n",MaxCOVoltageStep2); 

    //                     // Also clear all contents of the Array and make the counter back to zero again.
    //                     objRetrieveMinMaxVal.ClearContentsOfArray(CO_SENSOR);

    //                     // Timeout of 4 minutes is done, make the BlockCaliAPIfor2StepGas flag as false, so that after saveCurrentCalibStepResult, Calib 
    //                     // Func will be executed as usual.
    //                     BlockCaliAPIfor2StepGas = false;

    //                     // Store it separately in another variable so that it can be used in the next JSON Body.
    //                     UserInputforCOStep2 = UserEnteredValStep2;
    //                     // Store the SECOND PPM VALUE safely in a Map.
    //                     inMapCalibrationSensorValInfo[PPM_CO_REF2] = UserInputforCOStep2;
    //                     // Save the calculations in SPIFFS.
    //                     writeCalibDoubleValuesToFile(inMapCalibrationSensorValInfo);
    //                     Serial.printf("Second PPM Value (%0.2fPPM) Entered.\r\n", inMapCalibrationSensorValInfo[PPM_CO_REF2]);

    //                     // Store it separately in another variable so that it can be used in the next JSON Body.
    //                     MaxVoltValforCOSecondPPM = MaxCOVoltageStep2;
    //                     // Store the Maximum Voltage Value encountered safely in a Map for the SECOND PPM VALUE.We are not using pointers like in old firmware,
    //                     // So, we will retain the floating point precision just like in SF in MGD because the Map can only store integer value.
    //                     inMapCalibrationSensorValInfo[VMP_CO_REF2] = MaxVoltValforCOSecondPPM;
    //                     // Save the calculations in SPIFFS.
    //                     writeCalibDoubleValuesToFile(inMapCalibrationSensorValInfo);                        
    //                     Serial.printf("CO: Voltage(%0.2fPPM) %0.5f copied.\r\n", inMapCalibrationSensorValInfo[PPM_CO_REF2], inMapCalibrationSensorValInfo[VMP_CO_REF2]);

    //                     // sf aur ppm
    //                     // sensor_getParamFromHDC2080(CurTemp, CurHum);
    //                     // Calculate the sensitivity factor at 20 degrees and for displaying it in UI adjust the decimal precision.
    //                     COSensitivityFac = CO_calculateAlpha(CurTemp, mapCalibrationSensorValueInfo);
    //                     strCalibSensorMapStat = writeCalibDoubleValuesToFile(mapCalibrationSensorValueInfo);
    //                     CheckWriteToCalibrationSensorMapStatus(strCalibSensorMapStat);
    //                     Serial.printf("CO Alpha(20degrees) =, %0.5f copied.\r\n", mapCalibrationSensorValueInfo[VMP_CO_ALPHA_T]);

    //                     // Calculate the current PPM too.
    //                     CurrentCOVoltVal = getCOVoltage();
    //                     COcalculatedPPMVal = CO_calculatePPM(CurrentCOVoltVal, CurTemp);

    //                     // Find out the status which the CO has encountered.
    //                     if(COStat == CALIB_SENSOR_NEGATIVE_VOLTAGE_VAL) {

    //                         CalibStatCOStep2 = CALIB_SENSOR_NEGATIVE_VOLTAGE_VAL;
    //                         Serial.println("The Status for CO Calibration of Second step is:CALIB_SENSOR_NEGATIVE_VOLTAGE_VAL");
    //                         // Flush the value once detected.
    //                         COStat = "";

    //                     } else if(COCaliStat == CALIB_SENSOR_NOT_AVAILABLE) {

    //                         CalibStatCOStep2 = CALIB_SENSOR_NOT_AVAILABLE;
    //                         Serial.println("The Status for CO Calibration of Second step is:CALIB_SENSOR_NOT_AVAILABLE");
    //                         // Flush the value once detected.
    //                         COCaliStat = "";

    //                     } else {

    //                         CalibStatCOStep2 = CALIB_STATUS_OK;
    //                         Serial.println("The Status for CO Calibration of Second step is:CALIB_STATUS_OK");
    //                     }

    //                     // If SPIFFS has encountered any error while writing then send that error as highest priority.
    //                     CalibStatCOStep2 = (strSPIFFSSensorStat != CALIB_STATUS_OK) ? strSPIFFSSensorStat : CalibStatCOStep2;

    //                     // Fire an API common to all four Zero Air gases
    //                     PrepareJsonBodyForStepTWO(strParamName, Step1VoltageInStep1, Step1StatInfo, UserInputforCOStep2, MaxVoltValforCOSecondPPM, COcalculatedPPMVal, COSensitivityFac, CalibStatCOStep2);

    //                 } else if((hasTimeOutOccuredDuringSensorCal) || (hasTimeOutOccuredAfterSensorCal)) {

    //                     Serial.println("Timeout has occured for Step TWO of CO gas may be between the step TWO or after after step TWO");
    //                     // Fire an API common to all four Zero Air gases
    //                     PrepareJsonBodyForStepTWO(strParamName, Step1VoltageInStep1, Step1StatInfo, UserEnteredValStep2, MaxVoltValforCOSecondPPM, COcalculatedPPMVal, COSensitivityFac, CalibStatCOStep2);
    //                 }

    //             } else if(objCOWaitCalibDelay.isTimeOut()) {

    //                 Serial.println("3 minutes are done, starting to store CO values");
    //                 if(objCOCaliReadDelay.isTimeOut()) {
                        
    //                     objCOCaliReadDelay.setDelay(CO_READ_DELAY);
    //                     // If 4 minutes are not done keep on executing the below func to get the Highest Max Avg Voltage for CO.
    //                     CalculateMaxAvgVoltageOfCO();

    //                 }
                    
    //             }

    //         } else if(strParamName == VMP_O3) {

    //             // Do not send any other API while calibration of 2 step gas is going ON.
    //             BlockCaliAPIfor2StepGas = true;
    //             Serial.println("Blocking all APIs for Calibration for getting Min Voltage Val of O3 for Zero Air Gas Step TWO.");

    //             // Retreive the Min Voltage value of O3 only after 4 minutes timeout or fire the API after 30 minute timeout has occured.
    //             if(objO3StartCalibDelay.isTimeOut()) {

    //                 if((!hasTimeOutOccuredDuringSensorCal) && (!hasTimeOutOccuredAfterSensorCal)) {
    //                     // Retreive the Min Val.
    //                     MinO3VoltageStep2= objRetrieveMinMaxVal.RetrieveAvgVal(O3_SENSOR);
    //                     Serial.printf("The Min O3 Voltage value encountered is: %0.5f\r\n",MinO3VoltageStep2); 

    //                     // Also clear all contents of the Array and make the counter back to zero again.
    //                     objRetrieveMinMaxVal.ClearContentsOfArray(O3_SENSOR);

    //                     // Timeout of 4 minutes is done, make the BlockCaliAPIfor2StepGas flag as false, so that after saveCurrentCalibStepResult, Calib 
    //                     // Func will be executed as usual.
    //                     BlockCaliAPIfor2StepGas = false;

    //                     // Store it separately in another variable so that it can be used in the next JSON Body.
    //                     UserInputforO3Step2 = UserEnteredValStep2;
    //                     // Store the SECOND PPM VALUE safely in a Map.
    //                     inMapCalibrationSensorValInfo[PPM_O3_REF2] = UserInputforO3Step2;
    //                     // Save the calculations in SPIFFS.
    //                     writeCalibDoubleValuesToFile(inMapCalibrationSensorValInfo);
    //                     Serial.printf("Second PPM Value (%0.2fPPM) Entered.\r\n", inMapCalibrationSensorValInfo[PPM_O3_REF2]);

    //                     // Store it separately in another variable so that it can be used in the next JSON Body.
    //                     MinVoltValforO3SecondPPM = MinO3VoltageStep2;
    //                     // Store the Minimum Voltage Value encountered safely in a Map for the SECOND PPM VALUE.We are not using pointers like in old firmware,
    //                     // So, we will retain the floating point precision just like in SF in MGD because the Map can only store integer value.
    //                     inMapCalibrationSensorValInfo[VMP_O3_REF2] = MinVoltValforO3SecondPPM;
    //                     // Save the calculations in SPIFFS.
    //                     writeCalibDoubleValuesToFile(inMapCalibrationSensorValInfo);
    //                     Serial.printf("O3: Voltage(%0.2fPPM) %0.5f copied.\r\n", inMapCalibrationSensorValInfo[PPM_O3_REF2], inMapCalibrationSensorValInfo[VMP_O3_REF2]);

    //                     // sf aur ppm
    //                     // sensor_getParamFromHDC2080(CurTemp, CurHum);
    //                     // Calculate the sensitivity factor at 20 degrees and for displaying it in UI adjust the decimal precision.
    //                     O3SensitivityFac = O3_calculateSF(CurTemp, mapCalibrationSensorValueInfo);
    //                     strCalibSensorMapStat = writeCalibDoubleValuesToFile(mapCalibrationSensorValueInfo);
    //                     CheckWriteToCalibrationSensorMapStatus(strCalibSensorMapStat);
    //                     Serial.printf("O3 SF(20degrees) =, %0.5f copied.\r\n", mapCalibrationSensorValueInfo[VMP_O3_SF]);

    //                     // Calculate the current PPM too.
    //                     CurrentO3VoltVal = getO3Voltage();
    //                     O3calculatedPPMVal = O3_calculatePPM(CurrentO3VoltVal, CurTemp);

    //                     // Find out the status which the O3 has encountered.
    //                     if(O3Stat == CALIB_SENSOR_NEGATIVE_VOLTAGE_VAL) {

    //                         CalibStatO3Step2 = CALIB_SENSOR_NEGATIVE_VOLTAGE_VAL;
    //                         Serial.println("The Status for O3 Calibration of Second step is:CALIB_SENSOR_NEGATIVE_VOLTAGE_VAL");
    //                         // Flush the value once detected.
    //                         O3Stat = "";

    //                     } else if(O3CaliStat == CALIB_SENSOR_NOT_AVAILABLE) {

    //                         CalibStatO3Step2 = CALIB_SENSOR_NOT_AVAILABLE;
    //                         Serial.println("The Status for O3 Calibration of Second step is:CALIB_SENSOR_NOT_AVAILABLE");
    //                         // Flush the value once detected.
    //                         O3CaliStat = "";

    //                     } else {

    //                         CalibStatO3Step2 = CALIB_STATUS_OK;
    //                         Serial.println("The Status for O3 Calibration of Second step is:CALIB_STATUS_OK");
    //                     }

    //                     // If SPIFFS has encountered any error while writing then send that error as highest priority.
    //                     CalibStatO3Step2 = (strSPIFFSSensorStat != CALIB_STATUS_OK) ? strSPIFFSSensorStat : CalibStatO3Step2;

    //                     // Fire an API common to all four Zero Air gases
    //                     PrepareJsonBodyForStepTWO(strParamName, Step1VoltageInStep1, Step1StatInfo, UserInputforO3Step2, MinVoltValforO3SecondPPM, O3calculatedPPMVal, O3SensitivityFac, CalibStatO3Step2); 

    //                 } else if((hasTimeOutOccuredDuringSensorCal) || (hasTimeOutOccuredAfterSensorCal)) {

    //                     Serial.println("Timeout has occured for Step TWO of O3 gas may be between the step TWO or after after step TWO");
    //                     // Fire an API common to all four Zero Air gases
    //                     PrepareJsonBodyForStepTWO(strParamName, Step1VoltageInStep1, Step1StatInfo, UserEnteredValStep2, MinVoltValforO3SecondPPM, O3calculatedPPMVal, O3SensitivityFac, CalibStatO3Step2); 
    //                 }

    //             } else if(objO3WaitCalibDelay.isTimeOut()) {

    //                 Serial.println("3 minutes are done, starting to store O3 values");
    //                 if(objO3CaliReadDelay.isTimeOut()) {
                        
    //                     objO3CaliReadDelay.setDelay(O3_READ_DELAY);
    //                     // If 4 minutes are not done keep on executing the below func to get the Lowest Min Avg Voltage for O3.
    //                     CalculateMinAvgVoltageOfO3();

    //                 }
                    
    //             }

    //         } else if(strParamName == VMP_H2S) {
                
    //             // Do not send any other API while calibration of 2 step gas is going ON.
    //             BlockCaliAPIfor2StepGas = true;
    //             Serial.println("Blocking all APIs for Calibration for getting Max Voltage Val of H2S for Zero Air Gas Step TWO.");

    //             // Retreive the Max Voltage value of H2S only after 4 minutes timeout or fire the API after 30 minute timeout has occured.
    //             if(objH2SStartCalibDelay.isTimeOut()) {

    //                 if((!hasTimeOutOccuredDuringSensorCal) && (!hasTimeOutOccuredAfterSensorCal)) {
    //                     // Retreive the Max Val.
    //                     MaxH2SVoltageStep2= objRetrieveMinMaxVal.RetrieveAvgVal(H2S_SENSOR);
    //                     Serial.printf("The Max H2S Voltage value encountered is: %0.5f\r\n",MaxH2SVoltageStep2); 

    //                     // Also clear all contents of the Array and make the counter back to zero again.
    //                     objRetrieveMinMaxVal.ClearContentsOfArray(H2S_SENSOR);

    //                     // Timeout of 4 minutes is done, make the BlockCaliAPIfor2StepGas flag as false, so that after saveCurrentCalibStepResult, Calib 
    //                     // Func will be executed as usual.
    //                     BlockCaliAPIfor2StepGas = false;

    //                     // Store it separately in another variable so that it can be used in the next JSON Body.
    //                     UserInputforH2SStep2 = UserEnteredValStep2;
    //                     // Store the SECOND PPM VALUE safely in a Map.
    //                     inMapCalibrationSensorValInfo[PPM_H2S_REF2] = UserInputforH2SStep2;
    //                     // Save the calculations in SPIFFS.
    //                     writeCalibDoubleValuesToFile(inMapCalibrationSensorValInfo);
    //                     Serial.printf("Second PPM Value (%0.2fPPM) Entered.\r\n", inMapCalibrationSensorValInfo[PPM_H2S_REF2]);

    //                     // Store it separately in another variable so that it can be used in the next JSON Body.
    //                     MaxVoltValforH2SSecondPPM = MaxH2SVoltageStep2;
    //                     // Store the Maximum Voltage Value encountered safely in a Map for the SECOND PPM VALUE.We are not using pointers like in old firmware,
    //                     // So, we will retain the floating point precision just like in SF in MGD because the Map can only store integer value.
    //                     inMapCalibrationSensorValInfo[VMP_H2S_REF2] = MaxVoltValforH2SSecondPPM;
    //                     // Save the calculations in SPIFFS.
    //                     writeCalibDoubleValuesToFile(inMapCalibrationSensorValInfo);
    //                     Serial.printf("H2S: Voltage(%0.2fPPM) %0.5f copied.\r\n", inMapCalibrationSensorValInfo[PPM_H2S_REF2], inMapCalibrationSensorValInfo[VMP_H2S_REF2]);

    //                     // sf aur ppm
    //                     // sensor_getParamFromHDC2080(CurTemp, CurHum);
    //                     // Calculate the sensitivity factor at 20 degrees and for displaying it in UI adjust the decimal precision.
    //                     H2SSensitivityFac = H2S_calculateSF(CurTemp, mapCalibrationSensorValueInfo);
    //                     strCalibSensorMapStat = writeCalibDoubleValuesToFile(mapCalibrationSensorValueInfo);
    //                     CheckWriteToCalibrationSensorMapStatus(strCalibSensorMapStat);
    //                     Serial.printf("H2S SF(20degrees) =, %0.5f copied.\r\n", mapCalibrationSensorValueInfo[VMP_H2S_SF]);

    //                     // Calculate the current PPM too.
    //                     CurrentH2SVoltVal = getH2SVoltage();
    //                     H2ScalculatedPPMVal = H2S_calculatePPM(CurrentH2SVoltVal, CurTemp);

    //                     // Find out the status which the H2S has encountered.
    //                     if(H2SStat == CALIB_SENSOR_NEGATIVE_VOLTAGE_VAL) {

    //                         CalibStatH2SStep2 = CALIB_SENSOR_NEGATIVE_VOLTAGE_VAL;
    //                         Serial.println("The Status for H2S Calibration of Second step is:CALIB_SENSOR_NEGATIVE_VOLTAGE_VAL");
    //                         // Flush the value once detected.
    //                         H2SStat = "";

    //                     } else if(H2SCaliStat == CALIB_SENSOR_NOT_AVAILABLE) {

    //                         CalibStatH2SStep2 = CALIB_SENSOR_NOT_AVAILABLE;
    //                         Serial.println("The Status for H2S Calibration of Second step is:CALIB_SENSOR_NOT_AVAILABLE");
    //                         // Flush the value once detected.
    //                         H2SCaliStat = "";
                            
    //                     } else {

    //                         CalibStatH2SStep2 = CALIB_STATUS_OK;
    //                         Serial.println("The Status for H2S Calibration of Second step is:CALIB_STATUS_OK");
    //                     }

    //                     // If SPIFFS has encountered any error while writing then send that error as highest priority.
    //                     CalibStatH2SStep2 = (strSPIFFSSensorStat != CALIB_STATUS_OK) ? strSPIFFSSensorStat : CalibStatH2SStep2;

    //                     // Fire an API common to all four Zero Air gases
    //                     PrepareJsonBodyForStepTWO(strParamName, Step1VoltageInStep1, Step1StatInfo, UserInputforH2SStep2, MaxVoltValforH2SSecondPPM, H2ScalculatedPPMVal, H2SSensitivityFac, CalibStatH2SStep2); 

    //                 } else if((hasTimeOutOccuredDuringSensorCal) || (hasTimeOutOccuredAfterSensorCal)) {

    //                     Serial.println("Timeout has occured for Step TWO of H2S gas may be between the step TWO or after after step TWO");
    //                     // Fire an API common to all four Zero Air gases
    //                     PrepareJsonBodyForStepTWO(strParamName, Step1VoltageInStep1, Step1StatInfo, UserEnteredValStep2, MaxVoltValforH2SSecondPPM, H2ScalculatedPPMVal, H2SSensitivityFac, CalibStatH2SStep2); 
    //                 }

    //             } else if(objH2SWaitCalibDelay.isTimeOut()) {

    //                 Serial.println("3 minutes are done, starting to store H2S values");
    //                 if(objH2SCaliReadDelay.isTimeOut()) {
                        
    //                     objH2SCaliReadDelay.setDelay(H2S_READ_DELAY);
    //                     // If 4 minutes are not done keep on executing the below func to get the Highest Max Avg Voltage for H2S.
    //                     CalculateMaxAvgVoltageOfH2S();

    //                 }
                    
    //             }

    //         } else if(strParamName == VMP_SO2) {

    //             // Do not send any other API while calibration of 2 step gas is going ON.
    //             BlockCaliAPIfor2StepGas = true;
    //             Serial.println("Blocking all APIs for Calibration for getting Max Voltage Val of SO2 for Zero Air Gas Step TWO.");

    //             // Retreive the Max Voltage value of H2S only after 4 minutes timeout or fire the API after 30 minute timeout has occured.
    //             if(objSO2StartCalibDelay.isTimeOut()) {

    //                 if((!hasTimeOutOccuredDuringSensorCal) && (!hasTimeOutOccuredAfterSensorCal)) {
    //                     // Retreive the Max Val.
    //                     MaxSO2VoltageStep2= objRetrieveMinMaxVal.RetrieveAvgVal(SO2_SENSOR);
    //                     Serial.printf("The Max SO2 Voltage value encountered is: %0.5f\r\n",MaxSO2VoltageStep2); 

    //                     // Also clear all contents of the Array and make the counter back to zero again.
    //                     objRetrieveMinMaxVal.ClearContentsOfArray(SO2_SENSOR);

    //                     // Timeout of 4 minutes is done, make the BlockCaliAPIfor2StepGas flag as false, so that after saveCurrentCalibStepResult, Calib 
    //                     // Func will be executed as usual.
    //                     BlockCaliAPIfor2StepGas = false;

    //                     // Store it separately in another variable so that it can be used in the next JSON Body.
    //                     UserInputforSO2Step2 = UserEnteredValStep2;
    //                     // Store the SECOND PPM VALUE safely in a Map.
    //                     inMapCalibrationSensorValInfo[PPM_SO2_REF2] = UserInputforSO2Step2;
    //                     // Save the calculations in SPIFFS.
    //                     writeCalibDoubleValuesToFile(inMapCalibrationSensorValInfo);
    //                     Serial.printf("Second PPM Value (%0.2fPPM) Entered.\r\n", inMapCalibrationSensorValInfo[PPM_SO2_REF2]);

    //                     // Store it separately in another variable so that it can be used in the next JSON Body.
    //                     MaxVoltValforSO2SecondPPM = MaxSO2VoltageStep2;
    //                     // Store the Maximum Voltage Value encountered safely in a Map for the SECOND PPM VALUE.We are not using pointers like in old firmware,
    //                     // So, we will retain the floating point precision just like in SF in MGD because the Map can only store integer value.
    //                     inMapCalibrationSensorValInfo[VMP_SO2_REF2] = MaxVoltValforSO2SecondPPM;
    //                     // Save the calculations in SPIFFS.
    //                     writeCalibDoubleValuesToFile(inMapCalibrationSensorValInfo);
    //                     Serial.printf("SO2: Voltage(%0.2fPPM) %0.5f copied.\r\n", inMapCalibrationSensorValInfo[PPM_SO2_REF2], inMapCalibrationSensorValInfo[VMP_SO2_REF2]);

    //                     // sf aur ppm
    //                     // sensor_getParamFromHDC2080(CurTemp, CurHum);
    //                     // Calculate the sensitivity factor at 20 degrees and for displaying it in UI adjust the decimal precision.
    //                     SO2SensitivityFac = SO2_calculateSF(CurTemp, mapCalibrationSensorValueInfo);
    //                     strCalibSensorMapStat = writeCalibDoubleValuesToFile(mapCalibrationSensorValueInfo);
    //                     CheckWriteToCalibrationSensorMapStatus(strCalibSensorMapStat);
    //                     Serial.printf("SO2 SF(20degrees) =, %0.5f copied.\r\n", mapCalibrationSensorValueInfo[VMP_SO2_SF]);

    //                     // Calculate the current PPM too.
    //                     CurrentSO2VoltVal = getSO2Voltage();
    //                     SO2calculatedPPMVal = SO2_calculatePPM(CurrentSO2VoltVal, CurTemp);

    //                     // Find out the status which the SO2 has encountered.
    //                     if(SO2Stat == CALIB_SENSOR_NEGATIVE_VOLTAGE_VAL) {

    //                         CalibStatSO2Step2 = CALIB_SENSOR_NEGATIVE_VOLTAGE_VAL;
    //                         Serial.println("The Status for SO2 Calibration of Second step is:CALIB_SENSOR_NEGATIVE_VOLTAGE_VAL");
    //                         // Flush the value once detected.
    //                         SO2Stat = "";

    //                     } else if(SO2CaliStat == CALIB_SENSOR_NOT_AVAILABLE) {

    //                         CalibStatSO2Step2 = CALIB_SENSOR_NOT_AVAILABLE;
    //                         Serial.println("The Status for SO2 Calibration of Second step is:CALIB_SENSOR_NOT_AVAILABLE");
    //                         // Flush the value once detected.
    //                         SO2CaliStat = "";

    //                     } else {

    //                         CalibStatSO2Step2 = CALIB_STATUS_OK;
    //                         Serial.println("The Status for SO2 Calibration of Second step is:CALIB_STATUS_OK");
    //                     }

    //                     // If SPIFFS has encountered any error while writing then send that error as highest priority.
    //                     CalibStatSO2Step2 = (strSPIFFSSensorStat != CALIB_STATUS_OK) ? strSPIFFSSensorStat : CalibStatSO2Step2;

    //                     // Fire an API common to all four Zero Air gases
    //                     PrepareJsonBodyForStepTWO(strParamName, Step1VoltageInStep1, Step1StatInfo, UserInputforSO2Step2, MaxVoltValforSO2SecondPPM, SO2calculatedPPMVal, SO2SensitivityFac, CalibStatSO2Step2); 

    //                 } else if((hasTimeOutOccuredDuringSensorCal) || (hasTimeOutOccuredAfterSensorCal)) {

    //                     Serial.println("Timeout has occured for Step TWO of SO2 gas may be between the step TWO or after after step TWO");
    //                     // Fire an API common to all four Zero Air gases
    //                     PrepareJsonBodyForStepTWO(strParamName, Step1VoltageInStep1, Step1StatInfo, UserEnteredValStep2, MaxVoltValforSO2SecondPPM, SO2calculatedPPMVal, SO2SensitivityFac, CalibStatSO2Step2); 
    //                 }

    //             } else if(objSO2WaitCalibDelay.isTimeOut()) {

    //                 Serial.println("3 minutes are done, starting to store SO2 values");
    //                 if(objSO2CaliReadDelay.isTimeOut()) {
                        
    //                     objSO2CaliReadDelay.setDelay(SO2_READ_DELAY);
    //                     // If 4 minutes are not done keep on executing the below func to get the Highest Max Avg Voltage for SO2.
    //                     CalculateMaxAvgVoltageOfSO2();

    //                 }
                    
    //             }

    //         } else {

    //             Serial.println("Undefined Pram Obtained for some Zero Air Gas Param.Please check. " +  strParamName);
    //         }

    //     } else {

    //         Serial.println("Undefined Step Obtained for some Zero Air Gas Param: " +  CalibStepNum);
    //     }

    // } else 
    if(strParamName == VMP_RTC) {

        // Refer TEMP Step 3 for guidance.
        // Do not calculate again if timeout has occured.
        if((!hasTimeOutOccuredDuringSensorCal) && (!hasTimeOutOccuredAfterSensorCal)) {
    
            int num = RTCUnixTimeStamp.length();
            // Declaring character array 
            char Unixchar[num + 1]; 
            // Copying the contents of the string to char array 
            strcpy(Unixchar, RTCUnixTimeStamp.c_str()); 
            setRTCTimeFromUNIX(Unixchar);
            // Check if this function gives time immediately.
            strCalibResultStat = ReadRTCTime(RtcCalibTimeDate, RtcCalibDate, RtcCalibTime);
            Serial.println("The Time after setting RTC is:");
            Serial.println(RtcCalibTimeDate);
            PrintRtcTime(RtcCalibTimeDate, RTCSetUNIXTime);
            Serial.println("The UNIX TimeStamp after setting RTC is:");
            Serial.println(RTCSetUNIXTime);

            if(strCalibResultStat == RTC_DATE_TIME_VALID) {

                Serial.println("Proper time set in RTC");
                strCalibResultStat = CALIB_STATUS_OK;

            } else if(strCalibResultStat == RTC_DATE_TIME_INVALID) {

                Serial.println("Garbage Time set in RTC");
                strCalibResultStat = CALIB_STATUS_ERROR_SETTING_RTC;
            }

        }

        if(hasTimeOutOccuredDuringSensorCal || hasTimeOutOccuredAfterSensorCal) {

            // If timeout has occured during the RTC calculation, then substitute here only and send the JSON body.In case of error send everything.
            strCalibResultStat = (hasTimeOutOccuredDuringSensorCal == true) ? CALIB_TIMEOUT_WAITING_STEP_INPUT : strCalibResultStat;

            // Send this ERROR Body Json for timeouts or for any Calibration Error.Check if the last step has 'OK' Status.If not, do not send the PostCalOutput and send the FinalParamCalibStatus as false.
            // UserEnteredValStep1 won't be from API cause only param will be provided.This will be of getcurrentUTCdatetime API.
            strBodySaveCalibResult = String("{") +
                                    "\"DeviceID\": \"" + inMapDeviceInfo[V_DEVICE_ID] + "\"," +
                                    "\"DeviceAuth\": \"" + inMapDeviceInfo[V_DEVICE_AUTH] + "\"," +
                                    "\"MeasuredParam\": \"" + strParamName + "\"," +
                                    "\"CalibValues\": {" +
                                                    "\"Step1Inp\": \"" + RTCUnixTimeStamp + "\"," +
                                                    "\"SrvrCurrentUTCDtTm\": \"" + UTCDateTime + "\" }," +
                                    "\"DevcCalibStatus\": {" +
                                                        "\"Step1\": \"" + strCalibResultStat + "\" ," +
                                                        "\"AllStepsDone\": true ," +
                                                        "\"FinalParamCalibStatus\": false }, " +
                                    "\"CalibTime\": null "
                                    "}";

            if(hasTimeOutOccuredDuringSensorCal) {

                Serial.println("Timeout has occured while executing RTC Step.Firing TimeOut API");
                // If the timeout has occured during the calibration process, then change the current status to TIMEOUT_WAITING_STEP_INPUT and fire the API.
                FireSaveCalibErrorToServer(strBodySaveCalibResult);                            
            
            } else if(hasTimeOutOccuredAfterSensorCal) {

                // No need to fire any API, just bring the device out of Calibration Mode thats all.
                Serial.println("Timeout has occured after executing RTC Step ONE.Moving Device out of Calibration Mode.");
                MoveDeviceOutOfCalibrationMode();

            }

        } else if((strCalibResultStat != CALIB_STATUS_OK) || (strCalibResultStat == CALIB_STATUS_OK)) {

            // We need to check the error time too so send everything to server if we get any error.
            if(strCalibResultStat != CALIB_STATUS_OK) {

                strBodySaveCalibResult = String("{") +
                                        "\"DeviceID\": \"" + inMapDeviceInfo[V_DEVICE_ID] + "\"," +
                                        "\"DeviceAuth\": \"" + inMapDeviceInfo[V_DEVICE_AUTH] + "\"," +
                                        "\"MeasuredParam\": \"" + strParamName + "\"," +
                                        "\"CalibValues\": {" +
                                                        "\"Step1Inp\": \"" + RTCUnixTimeStamp + "\"," +
                                                        "\"SrvrCurrentUTCDtTm\": \"" + UTCDateTime + "\"," + 
                                                        "\"PostCalOutput\": \"" + RTCSetUNIXTime + "\"," +
                                                        "\"DevcCurrentUTCDtTm\": \"" + RtcCalibTimeDate + "\" }, " +
                                        "\"DevcCalibStatus\": {" +
                                                            "\"Step1\": \"" + strCalibResultStat + "\" ," +
                                                            "\"AllStepsDone\": true ," +
                                                            "\"FinalParamCalibStatus\": false }, " +
                                        "\"CalibTime\": null "
                                        "}";

                Serial.println("The HTTP Body for Step ONE failure for RTC has been formed.Firing the API:saveCurrentCalibStepResult.Making the hasSensorCalculationsBegun flag false.");

            } else if(strCalibResultStat == CALIB_STATUS_OK) {

                strBodySaveCalibResult = String("{") +
                                        "\"DeviceID\": \"" + inMapDeviceInfo[V_DEVICE_ID] + "\"," +
                                        "\"DeviceAuth\": \"" + inMapDeviceInfo[V_DEVICE_AUTH] + "\"," +
                                        "\"MeasuredParam\": \"" + strParamName + "\"," +
                                        "\"CalibValues\": {" +
                                                        "\"Step1Inp\": \"" + RTCUnixTimeStamp + "\"," +
                                                        "\"SrvrCurrentUTCDtTm\": \"" + UTCDateTime + "\"," + 
                                                        "\"PostCalOutput\": \"" + RTCSetUNIXTime + "\"," +
                                                        "\"DevcCurrentUTCDtTm\": \"" + RtcCalibTimeDate + "\" }, " +
                                        "\"DevcCalibStatus\": {" +
                                                            "\"Step1\": \"" + strCalibResultStat + "\" ," +
                                                            "\"AllStepsDone\": true ," +
                                                            "\"FinalParamCalibStatus\": true }, " +
                                        "\"CalibTime\": null "
                                        "}";

                Serial.println("The HTTP Body for Step ONE for RTC has been formed.Firing the API:saveCurrentCalibStepResult.Making the hasSensorCalculationsBegun flag false.");

            }
                    
            hasSensorCalculationsBegun = false;
            
            // Send this Post Body and send it to the Server via HTTPS.
            FiresaveCurrentCalibStepResultStat(strBodySaveCalibResult);

        } else {

            Serial.println("Please check the Step ONE Status for RTC");
        }

    } else if(strParamName == "") {

        Serial.println("Encountered an Empty Param Name.Please Check");

        // Suppose the timeout has occured but the user has not invoked anything uptil 30 minutes and its a first time calibration for a new PCB,
        // Then the Param Name will be empty string.So check for that condition.
        if(hasTimeOutOccuredAfterSensorCal) {
                
            strBodyDevcCalibError = String("{") +
                                    "\"DeviceID\": \"" + inMapDeviceInfo[V_DEVICE_ID] + "\"," +
                                    "\"DeviceAuth\": \"" + inMapDeviceInfo[V_DEVICE_AUTH] + "\"," +
                                    "\"MeasuredParam\": 'NOPARAM', " +
                                    "\"CalibValues\": {""}, " +
                                    "\"DevcCalibStatus\": {" +
                                                        "\"StepStatus\": \"" + TimeOutStat + "\" }, " +
                                    "\"CalibTime\": null "
                                    "}";

            Serial.println("Timeout has occured before executing any of the Step.Firing TimeOut API");
            // If the timeout has occured before starting any of the calibration step, then change the current status to TIMEOUT_WAITING_STEP_INPUT and fire the API.                    
            FireSaveCalibErrorToServer(strBodyDevcCalibError);
        } else {

            Serial.println("Timeout has not occured before executing any of the Step");
        }

    } else {

        Serial.println("Unable to get MeasuredParamName for Calibration. Unknown Param Type: " + strParamName);
    }

    return 0.0f;
}

// void PrepareJsonBodyForZeroAirGasesStepONE(String Param, String ServerParam, String ServerStatStep1, float OutVoltage, String CalibStat) {

//     // Send this ERROR Body Json for timeouts or for any Calibration Error.Check if the last step has 'OK' Status.
//     // For error condition and if supppose the invokeStepOneAgain is true then too we will send the same body with just the status and no other info. 
//     // If timeout has occured during the sensor calculation, then substitute here only and send the JSON body.This may not happen as ESP can't multitask.
//     CalibStat = (hasTimeOutOccuredDuringSensorCal == true) ? CALIB_TIMEOUT_WAITING_STEP_INPUT : CalibStat;

//     if((CalibStat != CALIB_STATUS_OK) || hasTimeOutOccuredDuringSensorCal || hasTimeOutOccuredAfterSensorCal) {

//         strBodySaveCalibResult = String("{") +
//                                 "\"DeviceID\": \"" + mapDeviceInfo[V_DEVICE_ID] + "\"," +
//                                 "\"DeviceAuth\": \"" + mapDeviceInfo[V_DEVICE_AUTH] + "\"," +
//                                 "\"MeasuredParam\": \"" + Param + "\"," +
//                                 "\"CalibValues\": {" +
//                                                 "\"Step1Inp\": 0 }," +
//                                 "\"DevcCalibStatus\": {" "\"Step1\": \"" + CalibStat + "\" }, " +
//                                 "\"CalibTime\": null "
//                                 "}";

//         if(hasTimeOutOccuredDuringSensorCal) {

//             Serial.println("Timeout has occured while executing Zero Air Gas Step ONE.Firing TimeOut API." + Param);
//             // If the timeout has occured during the calibration process, then change the current status to TIMEOUT_WAITING_STEP_INPUT and fire the API.
//             FireSaveCalibErrorToServer(strBodySaveCalibResult);                            
        
//         } else if(hasTimeOutOccuredAfterSensorCal) {

//             // No need to fire any API, just bring the device out of Calibration Mode thats all.
//             Serial.println("Timeout has occured after executing Zero Air Gas Step ONE.Bringing device out of Calibration Mode." + Param);
//             MoveDeviceOutOfCalibrationMode();
            
//         } else {
            
//             // The HTTP Post Body is written just above the Timeout conditions.
//             Serial.println("The HTTP Body for Step ONE for failure for Zero Air gas has been formed.Firing the API:saveCurrentCalibStepResult.Making the hasSensorCalculationsBegun flag false." + Param);
//             hasSensorCalculationsBegun = false;
            
//             // Send this Post Body and send it to the Server via HTTPS.
//             FiresaveCurrentCalibStepResultStat(strBodySaveCalibResult);
            
//             // Check error status of Zero air gas. 
//             // Come out of Calibration Mode if any param of zero air gas calibration has encountered any error.
//             Serial.println("Error encountered for Step ONE for Param (Zero Air Gas)." + Param);

//         }

//     } else if(CalibStat == CALIB_STATUS_OK) {

//         if(Param == VMP_CO) {

//             // Check if the Map has values, meaning second step has been done previously or not.If Yes, then send the Second Step Values too, along with Step ONE, with newly calculated SF and PPM.
//             if( mapCalibrationSensorValueInfo[VMP_CO_REF2] == 0)  {

//                 // Send your actual body.We will make a separate function for this.
//                 FireJsonBodyForZeroAirGasesStepONE(Param, OutVoltage, CalibStat);

//             } else if( mapCalibrationSensorValueInfo[VMP_CO_REF2] != 0 ) {

//                 // sf aur ppm
//                 float MaxCOval = mapCalibrationSensorValueInfo[VMP_CO_REF2];
//                 float COppmval = mapCalibrationSensorValueInfo[PPM_CO_REF2];
//                 // sensor_getParamFromHDC2080(CurTemp, CurHum);
//                 // Calculate the sensitivity factor at 20 degrees and for displaying it in UI adjust the decimal precision.
//                 CORecalibSensitivityFac = CO_calculateAlpha(CurTemp, mapCalibrationSensorValueInfo);
//                 strCalibSensorMapStat = writeCalibDoubleValuesToFile(mapCalibrationSensorValueInfo);
//                 CheckWriteToCalibrationSensorMapStatus(strCalibSensorMapStat);
//                 Serial.printf("CO Alpha(20degrees) =, %0.5f copied.\r\n", mapCalibrationSensorValueInfo[VMP_CO_ALPHA_T]);

//                 // Calculate the current PPM too.
//                 CurrentRecalibCOVoltVal = getCOVoltage();
//                 CORecalibcalculatedPPMVal = CO_calculatePPM(CurrentRecalibCOVoltVal, CurTemp);

//                 // Send your actual body.We will make a separate function for this.We need to send sf and ppm just like Step TWO body along with SPIFFS Status.
//                 FireJsonBodyForRecalibOfZeroAirGasesStepONE(Param, OutVoltage, MaxCOval, COppmval, CORecalibSensitivityFac, CORecalibcalculatedPPMVal, CalibStat);

//             } else {

//                 Serial.println("Please check the conditions for CO Param");
//             }

//         } else if(Param == VMP_O3) {

//             // Check if the Map has values, meaning second step has been done previously or not.If Yes, then send the Second Step Values too, along with Step ONE, with newly calculated SF and PPM.
//             if( mapCalibrationSensorValueInfo[VMP_O3_REF2] == 0 ) {

//                 // Send your actual body.We will make a separate function for this.
//                 FireJsonBodyForZeroAirGasesStepONE(Param, OutVoltage, CalibStat);

//             } else if( mapCalibrationSensorValueInfo[VMP_O3_REF2] != 0 ) {

//                 // sf aur ppm
//                 float MinO3val = mapCalibrationSensorValueInfo[VMP_O3_REF2];
//                 float O3ppmval = mapCalibrationSensorValueInfo[PPM_O3_REF2];
//                 // sensor_getParamFromHDC2080(CurTemp, CurHum);
//                 // Calculate the sensitivity factor at 20 degrees and for displaying it in UI adjust the decimal precision.
//                 O3RecalibSensitivityFac = O3_calculateSF(CurTemp, mapCalibrationSensorValueInfo);
//                 strCalibSensorMapStat = writeCalibDoubleValuesToFile(mapCalibrationSensorValueInfo);
//                 CheckWriteToCalibrationSensorMapStatus(strCalibSensorMapStat);
//                 Serial.printf("O3 SF(20degrees) =, %0.5f copied.\r\n", mapCalibrationSensorValueInfo[VMP_O3_SF]);

//                 // Calculate the current PPM too.
//                 CurrentRecalibO3VoltVal = getO3Voltage();
//                 O3RecalibcalculatedPPMVal = O3_calculatePPM(CurrentRecalibO3VoltVal, CurTemp);

//                 // Send your actual body.We will make a separate function for this.We need to send sf and ppm just like Step TWO body along with SPIFFS Status.
//                 FireJsonBodyForRecalibOfZeroAirGasesStepONE(Param, OutVoltage, MinO3val, O3ppmval, O3RecalibSensitivityFac, O3RecalibcalculatedPPMVal, CalibStat);

//             } else {

//                 Serial.println("Please check the conditions for O3 Param");
//             }

//         } else if(Param == VMP_H2S) {

//             // Check if the Map has values, meaning second step has been done previously or not.If Yes, then send the Second Step Values too, along with Step ONE, with newly calculated SF and PPM.
//             if( mapCalibrationSensorValueInfo[VMP_H2S_REF2] == 0 ) {

//                 // Send your actual body.We will make a separate function for this.
//                 FireJsonBodyForZeroAirGasesStepONE(Param, OutVoltage, CalibStat);

//             } else if( mapCalibrationSensorValueInfo[VMP_H2S_REF2] != 0 ) {

//                 // sf aur ppm
//                 float MaxH2Sval = mapCalibrationSensorValueInfo[VMP_H2S_REF2];
//                 float H2Sppmval = mapCalibrationSensorValueInfo[PPM_H2S_REF2];
//                 // sensor_getParamFromHDC2080(CurTemp, CurHum);
//                 // Calculate the sensitivity factor at 20 degrees and for displaying it in UI adjust the decimal precision.
//                 H2SRecalibSensitivityFac = H2S_calculateSF(CurTemp, mapCalibrationSensorValueInfo);
//                 strCalibSensorMapStat = writeCalibDoubleValuesToFile(mapCalibrationSensorValueInfo);
//                 CheckWriteToCalibrationSensorMapStatus(strCalibSensorMapStat);
//                 Serial.printf("H2S SF(20degrees) =, %0.5f copied.\r\n", mapCalibrationSensorValueInfo[VMP_H2S_SF]);

//                 // Calculate the current PPM too.
//                 CurrentRecalibH2SVoltVal = getH2SVoltage();
//                 H2SRecalibcalculatedPPMVal = H2S_calculatePPM(CurrentRecalibH2SVoltVal, CurTemp);

//                 // Send your actual body.We will make a separate function for this.We need to send sf and ppm just like Step TWO body along with SPIFFS Status.
//                 FireJsonBodyForRecalibOfZeroAirGasesStepONE(Param, OutVoltage, MaxH2Sval, H2Sppmval, H2SRecalibSensitivityFac, H2SRecalibcalculatedPPMVal, CalibStat);

//             } else {

//                 Serial.println("Please check the conditions for H2S Param");
//             }

//         } else if(Param == VMP_SO2) {

//             // Check if the Map has values, meaning second step has been done previously or not.If Yes, then send the Second Step Values too, along with Step ONE, with newly calculated SF and PPM.
//             if( mapCalibrationSensorValueInfo[VMP_SO2_REF2] == 0 ) {

//                 // Send your actual body.We will make a separate function for this.
//                 FireJsonBodyForZeroAirGasesStepONE(Param, OutVoltage, CalibStat);

//             } else if( mapCalibrationSensorValueInfo[VMP_SO2_REF2] != 0 ) {

//                 // sf aur ppm
//                 float MaxSO2val = mapCalibrationSensorValueInfo[VMP_SO2_REF2];
//                 float SO2ppmval = mapCalibrationSensorValueInfo[PPM_SO2_REF2];
//                 // sensor_getParamFromHDC2080(CurTemp, CurHum);
//                 // Calculate the sensitivity factor at 20 degrees and for displaying it in UI adjust the decimal precision.
//                 SO2RecalibSensitivityFac = SO2_calculateSF(CurTemp, mapCalibrationSensorValueInfo);
//                 strCalibSensorMapStat = writeCalibDoubleValuesToFile(mapCalibrationSensorValueInfo);
//                 CheckWriteToCalibrationSensorMapStatus(strCalibSensorMapStat);
//                 Serial.printf("SO2 SF(20degrees) =, %0.5f copied.\r\n", mapCalibrationSensorValueInfo[VMP_SO2_SF]);

//                 // Calculate the current PPM too.
//                 CurrentRecalibSO2VoltVal = getSO2Voltage();
//                 SO2RecalibcalculatedPPMVal = SO2_calculatePPM(CurrentRecalibSO2VoltVal, CurTemp);

//                 // Send your actual body.We will make a separate function for this.We need to send sf and ppm just like Step TWO body along with SPIFFS Status.
//                 FireJsonBodyForRecalibOfZeroAirGasesStepONE(Param, OutVoltage, MaxSO2val, SO2ppmval, SO2RecalibSensitivityFac, SO2RecalibcalculatedPPMVal, CalibStat);

//             } else {

//                 Serial.println("Please check the conditions for SO2 Param");
//             }

//         } else {

//             Serial.println("Please check the Step ONE Param Name for Zero Air Gas" + Param);            
//         }

//     } else {

//         Serial.println("Please check the Step ONE Status for Zero Air Gas" + Param);
//     }

// }

// void FireJsonBodyForZeroAirGasesStepONE(String ZParam, float ZOutVoltage, String ZCalibStat) {

//     strBodySaveCalibResult = String("{") +
//                                 "\"DeviceID\": \"" + mapDeviceInfo[V_DEVICE_ID] + "\"," +
//                                 "\"DeviceAuth\": \"" + mapDeviceInfo[V_DEVICE_AUTH] + "\"," +
//                                 "\"MeasuredParam\": \"" + ZParam + "\"," +
//                                 "\"CalibValues\": {" +
//                                                 "\"Step1Inp\": 0," +
//                                                 "\"Step1Voltage\": " + ZOutVoltage + " }, " +
//                                 "\"DevcCalibStatus\": {" "\"Step1\": \"" + ZCalibStat + "\" }, " +
//                                 "\"CalibTime\": null "
//                                 "}";

//     Serial.println("The HTTP Body for Step ONE for Zero Air Gas has been formed.Firing the API:saveCurrentCalibStepResult.Making the hasSensorCalculationsBegun flag false." + Param);
//     hasSensorCalculationsBegun = false;

//     // Send this Post Body and send it to the Server via HTTPS.
//     FiresaveCurrentCalibStepResultStat(strBodySaveCalibResult);

// }

void FireJsonBodyForRecalibOfZeroAirGasesStepONE(String Param, float OutVoltage, float SecondStepVal, float ppmval, float RecalibSensitivityFac, float RecalibcalculatedPPMVal, String CalibStat) {

    // Prepare a JSON Body for Firing the API:saveCurrentCalibStepResult along with the encountered Min RS Value for Calib Status 'OK'.
    strBodySaveCalibResult = String("{") +
                            "\"DeviceID\": \"" + mapDeviceInfo[V_DEVICE_ID] + "\"," +
                            "\"DeviceAuth\": \"" + mapDeviceInfo[V_DEVICE_AUTH] + "\"," +
                            "\"MeasuredParam\": \"" + Param + "\"," +
                            "\"CalibValues\": {" +
                                            "\"Step1Inp\": 0," +
                                            "\"Step1Voltage\": " + OutVoltage + "," +
                                            "\"Step2Inp\": " + ppmval + "," +
                                            "\"Step2Voltage\": " + SecondStepVal + "," +
                                            "\"PostCalOutput\": " + RecalibcalculatedPPMVal + "," +
                                            "\"PostCalSensitivityFactor\": " + RecalibSensitivityFac + " }, " +
                            "\"DevcCalibStatus\": {" +
                                                "\"Step1\": \"" + CalibStat + "\" ," +
                                                "\"Step2\": \"" + Step2StatusForRecalibZeroGasStep1 + "\" ," +
                                                "\"AllStepsDone\": true ," +
                                                "\"FinalParamCalibStatus\": true }, " +
                            "\"CalibTime\": null "
                            "}";

    Serial.println("Recalibrated Step ONE again.Sending all final calculations back again to server." + Param);
    Serial.println("The HTTP Body for Step TWO for Zero Air Gas has been formed.Firing the API:saveCurrentCalibStepResult.Making the hasSensorCalculationsBegun flag false." + Param);

    hasSensorCalculationsBegun = false;

    // Send this Post Body and send it to the Server via HTTPS.
    FiresaveCurrentCalibStepResultStat(strBodySaveCalibResult);
}


void PrepareJsonBodyForStepTWO(String ZParamName, float ZVoltValforFirstPPM, String ZCalibStatStep1, float ZUserInput, float ZMaxVoltValforSecondPPM, float ZcalculatedPPMVal, float ZSensitivityFac, String ZCalibStatStep2) {

    // Send this ERROR Body Json for timeouts or for any Calibration Error.Check if the last step has 'OK' Status.

    // If timeout has occured during the sensor calculation, then substitute here only and send the JSON body.This may not happen as ESP can't multitask.But if timeout is fired first after timer of 5 min is done and hasSensorCalculationsBegun is still true
    // Then it may happen.This is rarest of rare case scenario.
    ZCalibStatStep2 = (hasTimeOutOccuredDuringSensorCal == true) ? CALIB_TIMEOUT_WAITING_STEP_INPUT : ZCalibStatStep2;

    if((ZCalibStatStep2 != CALIB_STATUS_OK) || hasTimeOutOccuredDuringSensorCal || hasTimeOutOccuredAfterSensorCal) {

        strBodySaveCalibResult = String("{") +
                                "\"DeviceID\": \"" + mapDeviceInfo[V_DEVICE_ID] + "\"," +
                                "\"DeviceAuth\": \"" + mapDeviceInfo[V_DEVICE_AUTH] + "\"," +
                                "\"MeasuredParam\": \"" + ZParamName + "\"," +
                                "\"CalibValues\": {" +
                                                "\"Step1Inp\": 0," +
                                                "\"Step1Voltage\": " + ZVoltValforFirstPPM + "," +
                                                "\"Step2Inp\": " + ZUserInput + " }," +
                                "\"DevcCalibStatus\": {" +
                                                    "\"Step1\": \"" + ZCalibStatStep1 + "\" ," +
                                                    "\"Step2\": \"" + ZCalibStatStep2 + "\" ," +
                                                    "\"AllStepsDone\": true ," +
                                                    "\"FinalParamCalibStatus\": false }, " +
                                "\"CalibTime\": null "
                                "}";

        if(hasTimeOutOccuredDuringSensorCal) {

            Serial.println("Timeout has occured while executing Zero Air Gas Step TWO.Firing TimeOut API." + ZParamName);
            // If the timeout has occured during the calibration process, then change the current status to TIMEOUT_WAITING_STEP_INPUT and fire the API.
            FireSaveCalibErrorToServer(strBodySaveCalibResult);                            
        
        } else if(hasTimeOutOccuredAfterSensorCal) {

            // No need to fire any API, just bring the device out of Calibration Mode thats all.
            Serial.println("Timeout has occured after executing Zero Air Gas Step TWO.Bringing device out of Calibration Mode." + ZParamName);
            MoveDeviceOutOfCalibrationMode();
            
        } else {

            // The HTTP Post Body is written just above the Timeout conditions.
            Serial.println("The HTTP Body for Step TWO failure for Zero Air Gas has been formed.Firing the API:saveCurrentCalibStepResult.Making the hasSensorCalculationsBegun flag false." + ZParamName);
            hasSensorCalculationsBegun = false;

            // Send this Post Body and send it to the Server via HTTPS.
            FiresaveCurrentCalibStepResultStat(strBodySaveCalibResult);
            
            // Check error status of Zero Air Gas.
            // Come out of Calibration Mode if any Zero Air Gas Step 2 calibration has encountered any error.
            Serial.println("Error encountered for Step TWO for Param (Zero Air Gas)." + ZParamName);

        }

    } else if(ZCalibStatStep2 == CALIB_STATUS_OK) {

        // Prepare a JSON Body for Firing the API:saveCurrentCalibStepResult along with the encountered Min RS Value for Calib Status 'OK'.
        strBodySaveCalibResult = String("{") +
                                "\"DeviceID\": \"" + mapDeviceInfo[V_DEVICE_ID] + "\"," +
                                "\"DeviceAuth\": \"" + mapDeviceInfo[V_DEVICE_AUTH] + "\"," +
                                "\"MeasuredParam\": \"" + ZParamName + "\"," +
                                "\"CalibValues\": {" +
                                                "\"Step1Inp\": 0," +
                                                "\"Step1Voltage\": " + ZVoltValforFirstPPM + "," +
                                                "\"Step2Inp\": " + ZUserInput + "," +
                                                "\"Step2Voltage\": " + ZMaxVoltValforSecondPPM + "," +
                                                "\"PostCalOutput\": " + ZcalculatedPPMVal + "," +
                                                "\"PostCalSensitivityFactor\": " + ZSensitivityFac + " }, " +
                                "\"DevcCalibStatus\": {" +
                                                    "\"Step1\": \"" + ZCalibStatStep1 + "\" ," +
                                                    "\"Step2\": \"" + ZCalibStatStep2 + "\" ," +
                                                    "\"AllStepsDone\": true ," +
                                                    "\"FinalParamCalibStatus\": true }, " +
                                "\"CalibTime\": null "
                                "}";
    
        Serial.println("The HTTP Body for Step TWO for Zero Air Gas has been formed.Firing the API:saveCurrentCalibStepResult.Making the hasSensorCalculationsBegun flag false." + ZParamName);
        hasSensorCalculationsBegun = false;
        
        // Send this Post Body and send it to the Server via HTTPS.
        FiresaveCurrentCalibStepResultStat(strBodySaveCalibResult);

    } else {

        Serial.println("Please check the Step TWO Status for Zero Air Gas" + ZParamName);
    }

}

// void CalculateMaxAvgRSforNO2() {

//     referenceRSNO2 = sensor_readRSofMICS2714();

//     if(referenceRSNO2 > 0) {

//         newRefRsNO2 = referenceRSNO2;

//         // Store the current NO2 Value in a variable.
//         Serial.printf("New RS @ 25dC & 50%%: %0.3f\r\n", newRefRsNO2);                                

//         // Store the incoming values safely in an Array.
//         objRetrieveMinMaxVal.StoreAvgVal(NO2_SENSOR, newRefRsNO2);

//     } else {

//         Serial.println("Sorry MICS2714 not ready. Try after some time.");
//         NO2CaliStat = CALIB_SENSOR_NOT_AVAILABLE;
//     }

// }

// void CalculateMaxAvgVoltageOfCO() {

//     referenceVoltStep2CO = sensor_readVoltageofTGS5141();

//     if(referenceVoltStep2CO > 0) {

//         newRefVoltStep2CO = referenceVoltStep2CO;

//         // Store the current CO Value in a variable.
//         Serial.printf("New Voltage @ 20dC & 50%%: %0.3f\r\n", newRefVoltStep2CO); 

//         // Store the incoming values safely in an Array.
//         objRetrieveMinMaxVal.StoreAvgVal(CO_SENSOR, newRefVoltStep2CO);

//     } else {

//         Serial.println("Sorry TGS5141 not ready. Try after some time.");
//         COCaliStat = CALIB_SENSOR_NOT_AVAILABLE;
//     }

// }

// void CalculateMinAvgVoltageOfO3() {

//     referenceVoltStep2O3 =  sensor_readVoltageofO3();

//     if(referenceVoltStep2O3 > 0) {

//         newRefVoltStep2O3 = referenceVoltStep2O3;

//         // Store the current O3 Value in a variable.
//         Serial.printf("New Voltage @ 20dC & 50%%: %0.3f\r\n", newRefVoltStep2O3); 

//         // Store the incoming values safely in an Array.
//         objRetrieveMinMaxVal.StoreAvgVal(O3_SENSOR, newRefVoltStep2O3);

//     } else {

//         Serial.println("Sorry SPEC(O3) not ready. Try after some time.");
//         O3CaliStat = CALIB_SENSOR_NOT_AVAILABLE;
//     }

// }

// void CalculateMaxAvgVoltageOfH2S() {

//     referenceVoltStep2H2S = sensor_readVoltageofH2S();

//     if(referenceVoltStep2H2S > 0) {

//         newRefVoltStep2H2S = referenceVoltStep2H2S;

//         // Store the current H2S Value in a variable.
//         Serial.printf("New Voltage @ 20dC & 50%%: %0.3f\r\n", newRefVoltStep2H2S);

//         // Store the incoming values safely in an Array.
//         objRetrieveMinMaxVal.StoreAvgVal(H2S_SENSOR, newRefVoltStep2H2S);

//     } else {

//         Serial.println("Sorry SPEC(H2S) not ready. Try after some time.");
//         H2SCaliStat = CALIB_SENSOR_NOT_AVAILABLE;
//     }

// }

// void CalculateMaxAvgVoltageOfSO2() {

//     referenceVoltStep2SO2 = sensor_readVoltageofSO2();

//     if(referenceVoltStep2SO2 > 0) {

//         newRefVoltStep2SO2 = referenceVoltStep2SO2;

//         // Store the current CO Value in a variable.
//         Serial.printf("New Voltage @ 20dC & 50%%: %0.3f\r\n", newRefVoltStep2SO2);

//         // Store the incoming values safely in an Array.
//         objRetrieveMinMaxVal.StoreAvgVal(SO2_SENSOR, newRefVoltStep2SO2);

//     } else {

//         Serial.println("Sorry SPEC(SO2) not ready. Try after some time.");
//         SO2CaliStat = CALIB_SENSOR_NOT_AVAILABLE;
//     }

// }

// void Step2CalculationForO3(float UserEnteredValStep2) {

//     // Retreive the Min Voltage value of O3 only after 4 minutes timeout or fire the API after 30 minute timeout has occured.
//     if(objO3StartCalibDelay.isTimeOut()) {

//         // to send to JSON Body even if timeout occurs.
//         float MinO3valStep1 = mapCalibrationSensorValueInfo[VMP_O3_REF1];

//         if((!hasTimeOutOccuredDuringSensorCal) && (!hasTimeOutOccuredAfterSensorCal)) {
//             // Retreive the Min Val.
//             MinO3VoltageStep2= objRetrieveMinMaxVal.RetrieveAvgVal(O3_SENSOR);
//             Serial.printf("The Min O3 Voltage value encountered is: %0.5f\r\n",MinO3VoltageStep2); 

//             // Also clear all contents of the Array and make the counter back to zero again.
//             objRetrieveMinMaxVal.ClearContentsOfArray(O3_SENSOR);

//             // Timeout of 4 minutes is done, make the BlockCaliAPIfor2StepGas flag as false, so that after saveCurrentCalibStepResult, Calib 
//             // Func will be executed as usual.
//             BlockCaliAPIfor2StepGas = false;

//             // Store it separately in another variable so that it can be used in the next JSON Body.
//             UserInputforO3Step2 = UserEnteredValStep2;
//             // Store the SECOND PPM VALUE safely in a Map.
//             mapCalibrationSensorValueInfo[PPM_O3_REF2] = UserInputforO3Step2;
//             // Save the calculations in SPIFFS.
//             writeCalibDoubleValuesToFile(mapCalibrationSensorValueInfo);
//             Serial.printf("Second PPM Value (%0.2fPPM) Entered.\r\n", mapCalibrationSensorValueInfo[PPM_O3_REF2]);

//             // Store it separately in another variable so that it can be used in the next JSON Body.
//             MinVoltValforO3SecondPPM = MinO3VoltageStep2;
//             // Store the Minimum Voltage Value encountered safely in a Map for the SECOND PPM VALUE.We are not using pointers like in old firmware,
//             // So, we will retain the floating point precision just like in SF in MGD because the Map can only store integer value.
//             mapCalibrationSensorValueInfo[VMP_O3_REF2] = MinVoltValforO3SecondPPM;
//             // Save the calculations in SPIFFS.
//             writeCalibDoubleValuesToFile(mapCalibrationSensorValueInfo);
//             Serial.printf("O3: Voltage(%0.2fPPM) %0.5f copied.\r\n", mapCalibrationSensorValueInfo[PPM_O3_REF2], mapCalibrationSensorValueInfo[VMP_O3_REF2]);

//             // sf aur ppm
//             // sensor_getParamFromHDC2080(CurTemp, CurHum);
//             // Calculate the sensitivity factor at 20 degrees and for displaying it in UI adjust the decimal precision.
//             O3SensitivityFac = O3_calculateSF(CurTemp, mapCalibrationSensorValueInfo);
//             strCalibSensorMapStat = writeCalibDoubleValuesToFile(mapCalibrationSensorValueInfo);
//             CheckWriteToCalibrationSensorMapStatus(strCalibSensorMapStat);
//             Serial.printf("O3 SF(20degrees) =, %0.5f copied.\r\n", mapCalibrationSensorValueInfo[VMP_O3_SF]);

//             // Calculate the current PPM too.
//             CurrentO3VoltVal = getO3Voltage();
//             O3calculatedPPMVal = O3_calculatePPM(CurrentO3VoltVal, CurTemp);
            
//             // Find out the status which the O3 has encountered.
//             if(O3Stat == CALIB_SENSOR_NEGATIVE_VOLTAGE_VAL) {

//                 CalibStatO3Step2 = CALIB_SENSOR_NEGATIVE_VOLTAGE_VAL;
//                 Serial.println("The Status for O3 Calibration of Second step is:CALIB_SENSOR_NEGATIVE_VOLTAGE_VAL");
//                 // Flush the value once detected.
//                 O3Stat = "";

//             } else if(O3CaliStat == CALIB_SENSOR_NOT_AVAILABLE) {

//                 CalibStatO3Step2 = CALIB_SENSOR_NOT_AVAILABLE;
//                 Serial.println("The Status for O3 Calibration of Second step is:CALIB_SENSOR_NOT_AVAILABLE");
//                 // Flush the value once detected.
//                 O3CaliStat = "";

//             } else {

//                 CalibStatO3Step2 = CALIB_STATUS_OK;
//                 Serial.println("The Status for O3 Calibration of Second step is:CALIB_STATUS_OK");
//             }

//             // If SPIFFS has encountered any error while writing then send that error as highest priority.
//             CalibStatO3Step2 = (strSPIFFSSensorStat != CALIB_STATUS_OK) ? strSPIFFSSensorStat : CalibStatO3Step2;

//             // Fire an API common to all four Zero Air gases
//             PrepareJsonBodyForStepTWO(VMP_O3, MinO3valStep1, CALIB_STATUS_OK, UserInputforO3Step2, MinVoltValforO3SecondPPM, O3calculatedPPMVal, O3SensitivityFac, CalibStatO3Step2); 

//         } else if((hasTimeOutOccuredDuringSensorCal) || (hasTimeOutOccuredAfterSensorCal)) {

//             Serial.println("Timeout has occured for Step TWO of O3 gas may be between the step TWO or after after step TWO");
//             // Fire an API common to all four Zero Air gases
//             PrepareJsonBodyForStepTWO(VMP_O3, MinO3valStep1, CALIB_STATUS_OK, UserEnteredValStep2, MinVoltValforO3SecondPPM, O3calculatedPPMVal, O3SensitivityFac, CalibStatO3Step2); 
//         }

//     } else if(objO3WaitCalibDelay.isTimeOut()) {

//         Serial.println("3 minutes are done, starting to store O3 values");
//         if(objO3CaliReadDelay.isTimeOut()) {
            
//             objO3CaliReadDelay.setDelay(O3_READ_DELAY);
//             // If 4 minutes are not done keep on executing the below func to get the Lowest Min Avg Voltage for O3.
//             CalculateMinAvgVoltageOfO3();

//         }
        
//     }

// }

void CheckWriteToCalibrationMapStatus(String strStat) {

    if(strStat == STATUS_SUCCESS) {

        strSPIFFSStat = CALIB_STATUS_OK;
        Serial.println("Successfully written to SPIFFS");
    } else {

        strSPIFFSStat = CALIB_STATUS_SPIFFS_ERROR;
        Serial.println("Some error encountered while writing to SPIFFS");
        Serial.println(strStat);
    }

}

void CheckWriteToCalibrationSensorMapStatus(String strStat) {

    if(strStat == STATUS_SUCCESS) {

        strSPIFFSSensorStat = CALIB_STATUS_OK;
        Serial.println("Successfully written to SPIFFS");
    } else {

        strSPIFFSSensorStat = CALIB_STATUS_SPIFFS_ERROR;
        Serial.println("Some error encountered while writing to SPIFFS");
        Serial.println(strStat);
    }

}

void FireSaveCalibErrorToServer(String strPostBodyForTimeout) {

    strSaveTimeOutError = SendSaveCalibErrorToServer(mapConnectionInfo, mapDeviceInfo, strPostBodyForTimeout);
    if(strSaveTimeOutError == STATUS_SUCCESS) {

        Serial.println("Received SUCCESS for API:saveDeviceCalibError");
    } else {

        // Suppose there is internet issue too, bring the device out of calibration mode.
        Serial.println("Could not receive 'SUCCESS' for API:saveDeviceCalibError");
        Serial.println(strSaveTimeOutError);
    }

    // Move device out of calibration Mode after timeout has occured.
    MoveDeviceOutOfCalibrationMode();

}

void FiresaveCurrentCalibStepResultStat(String strPostBodyCalibStep) {

    strSaveCalibStepRes = SaveCalibrationStepResult(mapConnectionInfo, mapDeviceInfo, strPostBodyCalibStep);
    if(strSaveCalibStepRes == STATUS_SUCCESS) {

        Serial.println("Received SUCCESS for API:saveCurrentCalibStepResult");
        // Since it's trying again and again for 5 times it may try for 30 sec untill timeout occurs for http fail.So keep LED colour as YELLOW so we get an idea about it.And then when its successful maybe within those 5 tries then turn
        // The LED COLOUR as RASPBERRY again.Suppose its unsuccessful even after 5 tries then device comes out of Calib Mode and LED turns GREEN again.
        setSpecifiedIndicatorColorForLED(LED_COLOR_RASPBERRY);
        // TODO: Need to check whether to come out of calibration mode after every step.NO
        CalibCount = 0;
    } else {

        // TODO: Need to check whether to try to hit server again, because if API is not sucessful and if getCalibrationStepInfo 
        // Is invoked again, then sensor calculations will begin again which will cause any issue.DONE.
        Serial.println("Could not receive 'SUCCESS' for API:saveCurrentCalibStepResult");
        Serial.println(strSaveCalibStepRes);

        CalibCount ++;
        Serial.printf("CalibCount is %d\r\n", CalibCount);
        if(CalibCount >= 6) {

            // Still not successful, then come out of Cali Mode.
            Serial.println("Max 5 tries are done.Bringing device out of calibration mode");
            CalibCount = 0;
            MoveDeviceOutOfCalibrationMode();
        } else {

            // Since it's trying again and again for 5 times it may try for 30 sec untill timeout occurs for http fail.So keep LED colour as YELLOW so we get an idea about it.
            setSpecifiedIndicatorColorForLED(LED_COLOR_YELLOW);
            // Function will call itself again and again.This is function recursion.But try only for 5 times.Still not successful, then come out of Cali Mode.
            FiresaveCurrentCalibStepResultStat(strBodySaveCalibResult);
        }

    }

}

void MoveDeviceOutOfCalibrationMode() {

    Serial.println("Moving the Device out of the Calibration Mode.Making all Flags false");

    // Since it's out of Calib mode, keep the LED Colour as green.
    setSpecifiedIndicatorColorForLED(LED_COLOR_GREEN);

    // All Seven flags for calibration purpose are made false.
    isDevcinCalibrationMode = false;
    isAckforcalibSent = false;
    invokegetCalibStepInfoAgain = false;
    BlockCaliAPIfor2StepGas = false;
    
    // Flags related to timeouts.
    hasSensorCalculationsBegun = false;
    hasTimeOutOccuredDuringSensorCal = false;
    hasTimeOutOccuredAfterSensorCal = false;

}