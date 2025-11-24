#ifndef __V_COMPENSATION_H__
#define __V_COMPENSATION_H__

#include <Arduino.h>
#include "stdint.h"


#define LPG_REF_TEMP            20.0f
#define LPG_REF_HUM             65.0f

#define NO2_REF_TEMP            25.0f
#define NO2_REF_HUM             50.0f

//Select Two Reference PPM points, do calibration and no need to change in code
#define PPM_CO_REF1             0.0f                    //Ref1 PPM
#define PPM_CO_REF2            "PPM_CO_REF2"            //Ref2 PPM(We have to set this..according to the gas availability) frpm CLI.

//Select Two Reference PPM points, do calibration and no need to change in code
#define PPM_NO2_REF1           "PPM_NO2_REF1"           //Ref1 PPM(We have to set this..according to the gas availability)
#define PPM_NO2_REF2           "PPM_NO2_REF2"           //Ref2 PPM(We have to set this..according to the gas availability) from CLI.

//Select Two Reference PPM points, do calibration and no need to change in code
#define PPM_O3_REF1             0.0f                    //Ref1 PPM
#define PPM_O3_REF2             "PPM_O3_REF2"           //Ref2 PPM(We have to set this..according to the gas availability) from CLI.

//Select Two Reference PPM points, do calibration and no need to change in code
#define PPM_H2S_REF1            0.0f                    //Ref1 PPM
#define PPM_H2S_REF2            "PPM_H2S_REF2"          //Ref2 PPM(We have to set this..according to the gas availability) from CLI.

//Select Two Reference PPM points, do calibration and no need to change in code
#define PPM_SO2_REF1            0.0f                    //Ref1 PPM
#define PPM_SO2_REF2            "PPM_SO2_REF2"          //Ref2 PPM(We have to set this..according to the gas availability) from CLI.


float LPG_getRSAt20degC(float refR0, float currentTemp);
float LPG_getRSAt65percentRH(float refR0, float currentRH);

float NO2_getRSAt25degC(float currentTemp);
float NO2_getRSAt50percentRH(float currentHum);
double CalculateCompensatedRS(double RawRSVal, double RSTempComp, double RSHumComp);

float alpha_tempcompensate(int16_t Ctemperature);
uint32_t nh3_compensateCO2(uint32_t refADC, float currentCO2);

float CO_calculateAlpha(float currentTemp, std::map<String, double>& inMapCalibrationSensorInfo);
float CO_calculatePPM(float currentVoltage, float current_T);
float NO2_calculatePPM(double currentRsNO2, float currTemp, float currHum);
float O3_calculateSF(float currentTempO3, std::map<String, double>& inMapCalibrationSensorInfo);
float O3_calculatePPM(float currentVoltageO3, float currentTempO3);
float H2S_calculateSF(float currentTempH2S, std::map<String, double>& inMapCalibrationSensorInfo);
float H2S_calculatePPM(float currentVoltageH2S, float currentTempH2S);
float SO2_calculateSF(float currentTempSO2, std::map<String, double>& inMapCalibrationSensorInfo);
float SO2_calculatePPM(float currentVoltageSO2, float currentTempSO2);


#endif