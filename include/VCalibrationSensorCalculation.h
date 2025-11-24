#ifndef __V_CALIBRATIONSENSORCALCULATION_H__
#define __V_CALIBRATIONSENSORCALCULATION_H__

#include <Arduino.h>
#include <map>
#include "VSensors.h"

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
                            float PostCalibCalcValue);

void FireJsonBodyForRecalibOfZeroAirGasesStepONE(String Param, float OutVoltage, float SecondStepVal, float ppmval, float RecalibSensitivityFac, float RecalibcalculatedPPMVal, String CalibStat);
void PrepareJsonBodyForStepTWO(String ZParamName, float ZVoltValforFirstPPM, String ZCalibStatStep1, float ZUserInput, float ZMaxVoltValforSecondPPM, float ZcalculatedPPMVal, float ZSensitivityFac, String ZCalibStatStep2);
void FiresaveCurrentCalibStepResultStat(String strPostBodyCalibStep);
void FireSaveCalibErrorToServer(String strPostBodyForTimeout);
void CheckWriteToCalibrationMapStatus(String strStat);
void CheckWriteToCalibrationSensorMapStatus(String strStat);
void MoveDeviceOutOfCalibrationMode();


class SENSOR_RETRIEVE_MIN_MAX_VAL
{
protected:                              // Access Specifiers.
    double NO2AvgvalArray[100];
    long double NO2AvgVal;
    double NO2AvgValue;
    uint8_t NO2AvgCount;
    float O3AvgvalArray[100];
    float O3AvgVal;
    float O3AvgValue;
    uint8_t O3AvgCount;
    float COAvgvalArray[100];
    float COAvgVal;
    float COAvgValue;
    uint8_t COAvgCount;
    float H2SAvgvalArray[100];
    float H2SAvgVal;
    float H2SAvgValue;
    uint8_t H2SAvgCount;
    float SO2AvgvalArray[100];
    float SO2AvgVal;
    float SO2AvgValue;
    uint8_t SO2AvgCount;

public:
   SENSOR_RETRIEVE_MIN_MAX_VAL(){       // Constructor.
       NO2AvgVal     = 0;
       NO2AvgValue   = 0;
       NO2AvgCount   = 0;
       O3AvgVal      = 0;
       O3AvgValue    = 0;
       O3AvgCount    = 0;
       COAvgVal      = 0;
       COAvgValue    = 0;
       COAvgCount    = 0;
       H2SAvgVal     = 0;
       H2SAvgValue   = 0;
       H2SAvgCount   = 0;
       SO2AvgVal     = 0;
       SO2AvgValue   = 0;
       SO2AvgCount   = 0;
    }
    
    void StoreAvgVal(uint8_t ParamName, double ParamActualVal){ // Member functions.
        switch (ParamName){
            case NO2_SENSOR:
                NO2AvgvalArray[NO2AvgCount] = ParamActualVal;
                Serial.printf("NO2 Val stored is: %0.3f at count number: %d\r\n",ParamActualVal,NO2AvgCount);
                NO2AvgCount ++;
                if(NO2AvgCount == 100) {
                    NO2AvgCount = 0;
                }
                break;
            case O3_SENSOR:
                O3AvgvalArray[O3AvgCount] = ParamActualVal;
                Serial.printf("O3 Val stored is: %0.3f at count number: %d\r\n",ParamActualVal,O3AvgCount);
                O3AvgCount ++;
                if(O3AvgCount == 100) {
                    O3AvgCount = 0;
                }
                break;
            case CO_SENSOR:
                COAvgvalArray[COAvgCount] = ParamActualVal;
                Serial.printf("CO Val stored is: %0.3f at count number: %d\r\n",ParamActualVal,COAvgCount);
                COAvgCount ++;
                if(COAvgCount == 100) {
                    COAvgCount = 0;
                }
                break;
            case H2S_SENSOR:
                H2SAvgvalArray[H2SAvgCount] = ParamActualVal;
                Serial.printf("H2S Val stored is: %0.3f at count number: %d\r\n",ParamActualVal,H2SAvgCount);
                H2SAvgCount ++;
                if(H2SAvgCount == 100) {
                    H2SAvgCount = 0;
                }
                break;
            case SO2_SENSOR:
                SO2AvgvalArray[SO2AvgCount] = ParamActualVal;
                Serial.printf("SO2 Val stored is: %0.3f at count number: %d\r\n",ParamActualVal,SO2AvgCount);
                SO2AvgCount ++;
                if(SO2AvgCount == 100) {
                    SO2AvgCount = 0;
                }
                break;
            default:
                break;

        }
    }
    double RetrieveAvgVal(uint8_t ParamName){
        switch (ParamName){
            case NO2_SENSOR:
                Serial.println("Calculating average now for NO2");
                if(NO2AvgCount == 0) {
                    // Suppose the Count is 'Zero' as Sensor is not available then this function might not get executed and Count can remain Zero.
                    // So at such cases the Count needs to be kept as a non Zero number.
                    NO2AvgCount = 1;
                    Serial.println("Count is Zero.Considering it to be 'ONE' to avoid getting nan.");
                }
                for(int avg = 0; avg < NO2AvgCount; avg++) {

                    NO2AvgVal = NO2AvgVal + NO2AvgvalArray[avg];
                    Serial.printf("The value on adding is %0.3Lf\r\n",NO2AvgVal);
                }
                Serial.printf("The NO2 value after adding %0.3Lf\r\n",NO2AvgVal);
                NO2AvgValue = (NO2AvgVal/NO2AvgCount);
                Serial.printf("The Average NO2 is %0.3lf of count %d\r\n",NO2AvgValue,NO2AvgCount);
                return NO2AvgValue;
                break;
            case O3_SENSOR:
                Serial.println("Calculating average now for O3");
                if(O3AvgCount == 0) {
                    // Suppose the Count is 'Zero' as Sensor is not available then this function might not get executed and Count can remain Zero.
                    // So at such cases the Count needs to be kept as a non Zero number.
                    O3AvgCount = 1;
                    Serial.println("Count is Zero.Considering it to be 'ONE' to avoid getting nan.");
                }
                for(int O3avg = 0; O3avg < O3AvgCount; O3avg++) {

                    O3AvgVal = O3AvgVal + O3AvgvalArray[O3avg];
                    Serial.printf("The value on adding is %0.3f\r\n",O3AvgVal);
                }
                Serial.printf("The O3 value after adding %0.3f\r\n",O3AvgVal);
                O3AvgValue = (O3AvgVal/O3AvgCount);
                Serial.printf("The Average O3 is %0.3f of count %d\r\n",O3AvgValue,O3AvgCount);
                return O3AvgValue;
                break;
            case CO_SENSOR:
                Serial.println("Calculating average now for CO");
                if(COAvgCount == 0) {
                    // Suppose the Count is 'Zero' as Sensor is not available then this function might not get executed and Count can remain Zero.
                    // So at such cases the Count needs to be kept as a non Zero number.
                    COAvgCount = 1;
                    Serial.println("Count is Zero.Considering it to be 'ONE' to avoid getting nan.");
                }                
                for(int COavg = 0; COavg < COAvgCount; COavg++) {

                    COAvgVal = COAvgVal + COAvgvalArray[COavg];
                    Serial.printf("The value on adding is %0.3f\r\n",COAvgVal);
                }
                Serial.printf("The CO value after adding %0.3f\r\n",COAvgVal);
                COAvgValue = (COAvgVal/COAvgCount);
                Serial.printf("The Average CO is %0.3f of count %d\r\n",COAvgValue,COAvgCount);
                return COAvgValue;
                break;
            case H2S_SENSOR:
                Serial.println("Calculating average now for H2S");
                if(H2SAvgCount == 0) {
                    // Suppose the Count is 'Zero' as Sensor is not available then this function might not get executed and Count can remain Zero.
                    // So at such cases the Count needs to be kept as a non Zero number.
                    H2SAvgCount = 1;
                    Serial.println("Count is Zero.Considering it to be 'ONE' to avoid getting nan.");
                } 
                for(int H2Savg = 0; H2Savg < H2SAvgCount; H2Savg++) {

                    H2SAvgVal = H2SAvgVal + H2SAvgvalArray[H2Savg];
                    Serial.printf("The value on adding is %0.3f\r\n",H2SAvgVal);
                }
                Serial.printf("The H2S value after adding %0.3f\r\n",H2SAvgVal);
                H2SAvgValue = (H2SAvgVal/H2SAvgCount);
                Serial.printf("The Average H2S is %0.3f of count %d\r\n",H2SAvgValue,H2SAvgCount);
                return H2SAvgValue;
                break;
            case SO2_SENSOR:
                Serial.println("Calculating average now for SO2");
                if(SO2AvgCount == 0) {
                    // Suppose the Count is 'Zero' as Sensor is not available then this function might not get executed and Count can remain Zero.
                    // So at such cases the Count needs to be kept as a non Zero number.
                    SO2AvgCount = 1;
                    Serial.println("Count is Zero.Considering it to be 'ONE' to avoid getting nan.");
                } 
                for(int SO2avg = 0; SO2avg < SO2AvgCount; SO2avg++) {

                    SO2AvgVal = SO2AvgVal + SO2AvgvalArray[SO2avg];
                    Serial.printf("The value on adding is %0.3f\r\n",SO2AvgVal);
                }
                Serial.printf("The SO2 value after adding %0.3f\r\n",SO2AvgVal);
                SO2AvgValue = (SO2AvgVal/SO2AvgCount);
                Serial.printf("The Average SO2 is %0.3f of count %d\r\n",SO2AvgValue,SO2AvgCount);
                return SO2AvgValue;
                break;
            default:
                return 0.0;
                break;

        }  

    }
    void ClearContentsOfArray(uint8_t ParamName){

        switch (ParamName){
            case NO2_SENSOR:
                for(int cnt = 0; cnt < 100; cnt++){

                    NO2AvgvalArray[cnt] = 0;        
                }
                // Reset the Array Counter back to 'ZERO' when all the contents are cleared.Also clear the previously obtained Average Value(Very Imp otherwise the old value gets added up then).
                NO2AvgCount = 0;
                NO2AvgVal = 0.0;
                Serial.println("NO2 Array is cleared and count is made ZERO along with Avg Val");
                break;
            case O3_SENSOR:
                for(int cntO3 = 0; cntO3 < 100; cntO3++){

                    O3AvgvalArray[cntO3] = 0;        
                }
                // Reset the Array Counter back to 'ZERO' when all the contents are cleared.Also clear the previously obtained Average Value(Very Imp otherwise the old value gets added up then).
                O3AvgCount = 0;
                O3AvgVal = 0.0f;
                Serial.println("O3 Array is cleared and count is made ZERO along with Avg Val");
                break;
            case CO_SENSOR:
                for(int cntCO = 0; cntCO < 100; cntCO++){

                    COAvgvalArray[cntCO] = 0;        
                }
                // Reset the Array Counter back to 'ZERO' when all the contents are cleared.Also clear the previously obtained Average Value(Very Imp otherwise the old value gets added up then).
                COAvgCount = 0;
                COAvgVal = 0.0f;
                Serial.println("CO Array is cleared and count is made ZERO along with Avg Val");
                break;
            case H2S_SENSOR:
                for(int cntH2S = 0; cntH2S < 100; cntH2S++){

                    H2SAvgvalArray[cntH2S] = 0;        
                }
                // Reset the Array Counter back to 'ZERO' when all the contents are cleared.Also clear the previously obtained Average Value(Very Imp otherwise the old value gets added up then).
                H2SAvgCount = 0;
                H2SAvgVal = 0.0f;
                Serial.println("H2S Array is cleared and count is made ZERO along with Avg Val");
                break;
            case SO2_SENSOR:
                for(int cntSO2 = 0; cntSO2 < 100; cntSO2++){

                    SO2AvgvalArray[cntSO2] = 0;        
                }
                // Reset the Array Counter back to 'ZERO' when all the contents are cleared.Also clear the previously obtained Average Value(Very Imp otherwise the old value gets added up then).
                SO2AvgCount = 0;
                SO2AvgVal = 0.0f;
                Serial.println("SO2 Array is cleared and count is made ZERO along with Avg Val");
                break;
            default:
                break;

        }

    }   

};




#endif // __V_CALIBRATIONSENSORCALCULATION_H__