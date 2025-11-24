#include <stdlib.h>
#include <map>
#include <math.h>

#include "VCompensation.h"
#include "VDefines.h"

extern std::map<String, double> mapCalibrationSensorValueInfo;

// Compensate the Ref R0 at 20 degC
float LPG_getRSAt20degC(float RawRS, float currentTemp) {

    float factor = 0.0f;
    // If current Temp is very close to Ref Temp ie. more than 19.5 and less than 20.5, then no compensation
    if((currentTemp > (LPG_REF_TEMP - 0.5)) &&
        (currentTemp < (LPG_REF_TEMP + 0.5))) {
        Serial.printf("LPG: factor=1 for T=%0.3fdegC\r\n", currentTemp);
        return RawRS;
    }
    
    // Consider the 65% RH column only , for compensating the temperature.
    if(currentTemp >= 30.0f){
        factor = 0.79f - ((currentTemp-30.0f)*((0.79f-0.61f)/10));  // Divide by 10 , because difference in temperature is 10 degrees in table
    } else if(currentTemp >= 20.0f){
        factor = 1.00f - ((currentTemp-20.0f)*((1.00f-0.79f)/10));
    } else if(currentTemp >= 10.0f){
        factor = 1.23f - ((currentTemp-10.0f)*((1.23f-1.00f)/10));
    } else if(currentTemp < 10.0f){
        factor = 1.23f + ((10.0f-currentTemp)*((1.50f-1.23f)/10));
    } else {
        factor = 1.0f;
    }
    
    Serial.printf("LPG: factor=%0.4f for T=%0.3fdegC\r\n",factor, currentTemp); 
    return (RawRS / factor);
}

// Compensate the Ref R0 at 65% RH
float LPG_getRSAt65percentRH(float RawRS, float currentRH) {

    float factor = 0.0f;
    // If current RH , is very close to Ref RH ie. 65%(> 64.5 and < 65.5), then no compensation
    if((currentRH > (LPG_REF_HUM - 0.5)) &&
        (currentRH < (LPG_REF_HUM + 0.5))) {
        Serial.printf("LPG: factor=1 for RH=%0.3f%%\r\n", currentRH);
        return RawRS;
    }

    if(currentRH >= 65.0f){
        factor = 1.00f - ((currentRH-65.0f)*((1.00f-0.85f)/20));  // Difference between two humidities in table ie. 95% - 65% = 20
    } else if(currentRH < 65.0f){
        factor = 1.00f + ((65.0f-currentRH)*((1.19f-1.00f)/15));  // 65%-50% = 15
    } else if(currentRH < 50.0f){
        factor = 1.19f + ((50.0f-currentRH)*((1.52f-1.19f)/15));  // 50%-35% = 15
    } else {
        factor = 1.0f;
    } 
     
    Serial.printf("LPG: factor=%0.4f for RH=%0.3f%%\r\n",factor, currentRH); 
    return (RawRS / factor);
}

// Compensate the Ref Rs at 50% RH
float NO2_getRSAt50percentRH(float currentHum) {

    float No2factor = 0.0f;
    // If current RH , is very close to Ref RH ie. 50%(> 49.5 and < 50.5), then no compensation
    if((currentHum > (NO2_REF_HUM - 0.5)) &&
        (currentHum < (NO2_REF_HUM + 0.5))) {

        Serial.printf("NO2: factor=1 for RH=%0.3f%%\r\n", currentHum);
        No2factor = 1.0f;
        return No2factor;
    }

    if(currentHum > 50.0f){
        No2factor = (((2.4 * pow(10,-5)) * (currentHum - 50.0f)*(currentHum - 50.0f)) + (0.0019 * (currentHum - 50.0f)) + 1);

    } else if(currentHum < 50.0f){
        No2factor = (((2.4 * pow(10,-5)) * (50.0f - currentHum)*(50.0f - currentHum)) - (0.0019 * (50.0f - currentHum)) + 1);

    } else {
        No2factor = 1.0f;
    }

    Serial.printf("NO2: factor=%0.4f for RH=%0.3f%%\r\n",No2factor, currentHum); 
    return (No2factor);
}

// Compensate the Ref Rs at 25 degC
float NO2_getRSAt25degC(float currentTemp) {

    float No2factor = 0.0f;
    // If current Temp is very close to Ref Temp ie. more than 24.5 and less than 25.5, then no compensation
    if((currentTemp > (NO2_REF_TEMP - 0.5)) &&
        (currentTemp < (NO2_REF_TEMP + 0.5))) {
            
        Serial.printf("NO2: factor=1 for T=%0.3fdegC\r\n", currentTemp);
        No2factor = 1.0f;
        return No2factor;
    }
    
    if(currentTemp > 25.0f){
        No2factor = (((3.0 * pow(10,-3)) * (currentTemp - 25.0f)*(currentTemp - 25.0f)) + (0.027 * (currentTemp - 25.0f)) + 1);

    } else if(currentTemp < 25.0f){
        No2factor = (((3.0 * pow(10,-3)) * (currentTemp - 25.0f)*(currentTemp - 25.0f)) + (0.027 * (currentTemp - 25.0f)) + 1);

    } else {
        No2factor = 1.0f;
    }
    
    Serial.printf("NO2: factor=%0.4f for T=%0.3fdegC\r\n",No2factor, currentTemp); 
    return (No2factor);
}

double CalculateCompensatedRS(double RawRSVal, double RSTempComp, double RSHumComp) {

    double RSTempDiff, RSHumDiff, RSCompensated = 0.0;

    if(RSHumComp > 0){
        RSTempDiff =  (RSTempComp - RawRSVal);
        Serial.printf("The difference in Raw RS and Temp Comp RS is %0.3f\r\n",RSTempDiff);

        RSHumDiff = (RSHumComp - RawRSVal);
        Serial.printf("The difference in Raw RS and Hum Comp RS is %0.3f\r\n",RSHumDiff);

        RSCompensated = (RawRSVal + RSTempDiff + RSHumDiff);
        Serial.printf("The compensated RS is %0.3f\r\n",RSCompensated);
    }
    else{
        RSTempDiff =  (RSTempComp - RawRSVal);
        Serial.printf("The difference in Raw RS and Temp Comp RS is %0.3f\r\n",RSTempDiff);

        RSCompensated = (RawRSVal + RSTempDiff);
        Serial.printf("The compensated RS is %0.3f\r\n",RSCompensated);
    }

    return RSCompensated;
}


/*C1= 1000ppm, R1= 20kohm
C2= 3500ppm, R2= 2kohm
****And R value at the measuring point is R= 10kohm****
*/

// Log X = (Log3.5 X Log 0.5 + Log 0.1 X Log 1000 ) / Log 0.1
// where X = logPPM ; 3.5 = (C2 / C1); 0.5 = (10(RS for the ambient air) / 20); 0.1 = (2 / 20); C1 = 1000; C2 = 3500;
/*
    logPPM = ((log10(PPM_REF2/PPM_REF1)*log10(rs_at20dC/rs_REF1))+(log10(rs_REF2/rs_REF1)*log10(PPM_REF1)))/log10(rs_REF2/rs_REF1);
    ppm = pow(10, logPPM);

    if(ppm > 30.0f){
        ppm = 30.0f;    
    }

    Serial.printf("NH3: RS(%dPPM)=%0.3f, RS(%dPPM)=%0.3f, RS=%0.3f, RS(20dC)=%0.3f, PPM=%0.3f\r\n", 
                                        (int)PPM_REF1, rs_REF1, (int)PPM_REF2, rs_REF2, currentRS, rs_at20dC, ppm); 
    return ppm;
}
*/

float NO2_calculatePPM(double currentRsNO2, float currTemp, float currHum) {

    double rs_REF1=0.0, rs_REF2=0.0;
    float logPPM=0.0f, ppm=0.0f;

    if(currentRsNO2 == 0.0f ){
        return -1.0f;
    }

    // If calibration not done. This check is very important so as to getting invalid output due to division by 'Zero'.
    if( (mapCalibrationSensorValueInfo[VMP_NO2_REF1] == 0) ||
        (mapCalibrationSensorValueInfo[VMP_NO2_REF2] == 0) ||
        (mapCalibrationSensorValueInfo[PPM_NO2_REF1] == 0) ||
        (mapCalibrationSensorValueInfo[PPM_NO2_REF2] == 0) ){
        return -1.0f;
    }
    
    // For First Step we have choosen the Min RS value and stored its precision by using another Map.Its already at 20 degrees, so no need to compensate again.
    rs_REF1 = mapCalibrationSensorValueInfo[VMP_NO2_REF1];

    // For Second Step we have choosen the Min RS value and stored its precision by using another Map.Its already at 20 degrees, so no need to compensate again.
    rs_REF2 = mapCalibrationSensorValueInfo[VMP_NO2_REF2];     
    

    /*C1= 1000ppm, R1= 20kohm
    C2= 3500ppm, R2= 2kohm
    ****And R value at the measuring point is R= 10kohm****
    */
    // Log X = (Log3.5 X Log 0.5 + Log 0.1 X Log 1000 ) / Log 0.1
    // where X = logPPM ; 3.5 = (C2 / C1); 0.5 = (10(RS for the ambient air) / 20); 0.1 = (2 / 20); C1 = 1000; C2 = 3500;
    
    // Since we are not using pointers, we are simply saving the decimal precision by using another Map.
    float NO2FirstPPMVal  = mapCalibrationSensorValueInfo[PPM_NO2_REF1];

    // Since we are not using pointers, we are simply saving the decimal precision by using another Map.
    float NO2SecondPPMVal = mapCalibrationSensorValueInfo[PPM_NO2_REF2];
    
    
    logPPM = ((log10(NO2SecondPPMVal/NO2FirstPPMVal)*log10(currentRsNO2/rs_REF1))+(log10(rs_REF2/rs_REF1)*log10(NO2FirstPPMVal)))/log10(rs_REF2/rs_REF1);
    ppm = pow(10, logPPM);

    ppm = (ppm * 1000); // To convert PPM to PPB.

    if(ppm > 1500) {
        ppm = 1500;    
    }

    Serial.printf("NO2: RS(%0.2fPPM)=%0.5f, RS(%0.2fPPM)=%0.5f, RS(Compensated)=%0.5f, NO2(PPB)=%0.5f\r\n", 
                                        NO2FirstPPMVal, rs_REF1, NO2SecondPPMVal, rs_REF2, currentRsNO2, ppm); 
    Serial.println();

    return ppm;

}

float alpha_tempcompensate(int16_t Ctemperature) {

    float CompensationFact = 1.0f;
    switch(Ctemperature){
        case -10:
            CompensationFact=0.6745f;
            return CompensationFact;
            break;
        case -9:
            CompensationFact=0.6854f;
            return CompensationFact;
            break;
        case -8:
            CompensationFact=0.6963f;
            return CompensationFact;
            break;
        case -7:
            CompensationFact=0.7072f;
            return CompensationFact;
            break;
        case -6:
            CompensationFact=0.7181f;
            return CompensationFact;
            break;
        case -5:
            CompensationFact=0.7290f;
            return CompensationFact;
            break;
        case -4:
            CompensationFact=0.7399f;
            return CompensationFact;
            break;
        case -3:
            CompensationFact=0.7508f;
            return CompensationFact;
            break;
        case -2:
            CompensationFact=0.7617f;
            return CompensationFact;
            break;
        case -1:
            CompensationFact=0.7726f;
            return CompensationFact;
            break;
        case 0:
            CompensationFact=0.7835f;
            return CompensationFact;
            break;
        case 1:
            CompensationFact=0.7944f;
            return CompensationFact;
            break;
        case 2:
            CompensationFact=0.8053f;
            return CompensationFact;
            break;
        case 3:
            CompensationFact=0.8162f;
            return CompensationFact;
            break;
        case 4:
            CompensationFact=0.8271f;
            return CompensationFact;
            break;
        case 5:
            CompensationFact=0.8380f;
            return CompensationFact;
            break;
        case 6:
            CompensationFact=0.8489f;
            return CompensationFact;
            break;
        case 7:
            CompensationFact=0.8598f;
            return CompensationFact;
            break;
        case 8:
            CompensationFact=0.8707f;
            return CompensationFact;
            break;
        case 9:
            CompensationFact=0.8816f;
            return CompensationFact;
            break;
        case 10:
            CompensationFact=0.8925f;
            return CompensationFact;
            break;
        case 11:
            CompensationFact=0.9034f;
            return CompensationFact;
            break;
        case 12:
            CompensationFact=0.9143f;
            return CompensationFact;
            break;
        case 13:
            CompensationFact=0.9252f;
            return CompensationFact;
            break;
        case 14:
            CompensationFact=0.9361f;
            return CompensationFact;
            break;
        case 15:
            CompensationFact=0.9470f;
            return CompensationFact;
            break;
        case 16:
            CompensationFact=0.9579f;
            return CompensationFact;
            break;
        case 17:
            CompensationFact=0.9688f;
            return CompensationFact;
            break;
        case 18:
            CompensationFact=0.9797f;
            return CompensationFact;
            break;
        case 19:
            CompensationFact=0.9906f;
            return CompensationFact;
            break;
        case 20:
            CompensationFact=1.0f;
            return CompensationFact;
            break;
        case 21:
            CompensationFact=1.0075f;
            return CompensationFact;
            break;
        case 22:
            CompensationFact=1.0150f;
            return CompensationFact;
            break;
        case 23:
            CompensationFact=1.0225f;
            return CompensationFact;
            break;
        case 24:
            CompensationFact=1.0300f;
            return CompensationFact;
            break;
        case 25:
            CompensationFact=1.0375f;
            return CompensationFact;
            break;
        case 26:
            CompensationFact=1.0450f;
            return CompensationFact;
            break;
        case 27:
            CompensationFact=1.0525f;
            return CompensationFact;
            break;
        case 28:
            CompensationFact=1.0600f;
            return CompensationFact;
            break;
        case 29:
            CompensationFact=1.0675f;
            return CompensationFact;
            break;
        case 30:
            CompensationFact=1.0750f;
            return CompensationFact;
            break;
        case 31:
            CompensationFact=1.0825f;
            return CompensationFact;
            break;
        case 32:
            CompensationFact=1.0900f;
            return CompensationFact;
            break;
        case 33:
            CompensationFact=1.0975f;
            return CompensationFact;
            break;
        case 34:
            CompensationFact=1.1050f;
            return CompensationFact;
            break;
        case 35:
            CompensationFact=1.1125f;
            return CompensationFact;
            break;
        case 36:
            CompensationFact=1.1200f;
            return CompensationFact;
            break;
        case 37:
            CompensationFact=1.1275f;
            return CompensationFact;
            break;
        case 38:
            CompensationFact=1.1350f;
            return CompensationFact;
            break;
        case 39:
            CompensationFact=1.1425f;
            return CompensationFact;
            break;
        case 40:
            CompensationFact=1.1500f;
            return CompensationFact;
            break;
        case 41:
            CompensationFact=1.1575f;
            return CompensationFact;
            break;
        case 42:
            CompensationFact=1.1650f;
            return CompensationFact;
            break;
        case 43:
            CompensationFact=1.1725f;
            return CompensationFact;
            break;
        case 44:
            CompensationFact=1.1800f;
            return CompensationFact;
            break;
        case 45:
            CompensationFact=1.1875f;
            return CompensationFact;
            break;
        case 46:
            CompensationFact=1.1950f;
            return CompensationFact;
            break;
        case 47:
            CompensationFact=1.2025f;
            return CompensationFact;
            break;
        case 48:
            CompensationFact=1.2100f;
            return CompensationFact;
            break;
        case 49:
            CompensationFact=1.2175f;
            return CompensationFact;
            break;
        case 50:
            CompensationFact=1.2250f;
            return CompensationFact;
            break;
        default:
            CompensationFact=1.0f;
            return CompensationFact;
            break;
            
    }

}

float CO_calculateAlpha(float currentTemp, std::map<String, double>& inMapCalibrationSensorInfo) {

    float Volt_REF1=0.0, Volt_REF2=0.0;
    float alpha=0.0, alpha_twenty=0.0;
    float TempCompensation=0.0f;
    int16_t Current_Temp=0;
    
    if(currentTemp == 0.0f ){
        return -1.0f;
    }
    // if calibration not done. This check is very important so as to getting invalid output due to division by 'Zero'.
    if( (mapCalibrationSensorValueInfo[VMP_CO_REF1] == 0) ||
        (mapCalibrationSensorValueInfo[VMP_CO_REF2] == 0) ||
        (mapCalibrationSensorValueInfo[PPM_CO_REF2] == 0) ){
        return -1.0f;
    }

    // Calculate the two reference Voltage points.For precision we have stored it in another map.
    Volt_REF1 = mapCalibrationSensorValueInfo[VMP_CO_REF1];

    // For Second Step we have choosen the max voltage value and stored its precision.
    Volt_REF2 = mapCalibrationSensorValueInfo[VMP_CO_REF2];     
    
    // alpha=(known ppm voltage-voltage in clean air)/known ppm*RF(1MegaOhms)*10raised to -9.
    float COSecondPPMVal = mapCalibrationSensorValueInfo[PPM_CO_REF2];
    
    // alpha = ((Volt_REF2 - Volt_REF1 )/(COSecondPPMVal*470000*pow(10,-9)));  // Rf is 470k ohms.
    alpha = ((Volt_REF2 - Volt_REF1)/(COSecondPPMVal));                     // Since the RGain is not known, we are using Voltage/PPM as SF (Alpha)


    // Suppose the subtraction gives a negative value that means the Higher PPM voltage is less than
    // Baseline value(0PPM) and it's not correct.So the value is made 'ZERO'.
    if(alpha < 0.0) {                                                        
        alpha = 0.0f;
    }

    Serial.printf("Alpha =, %0.5f,",alpha);

    Current_Temp = (int16_t)currentTemp;
    TempCompensation = alpha_tempcompensate(Current_Temp);
    Serial.printf("TempComp =, %0.5f,",TempCompensation);

    // Since we are going from ambient to 20 degrees we need to Divide since we are going back to 20 deg. 
    alpha_twenty = (alpha/TempCompensation);
    Serial.printf("Alpha(20degrees) =, %0.5f\r\n",alpha_twenty);

    // Now we have to store this alpha value which is actually for 20 degrees because its Divided by CF.This represents the bar code sensitivity.
    inMapCalibrationSensorInfo[VMP_CO_ALPHA_T] = alpha_twenty;

    return alpha_twenty;

}

float CO_calculatePPM(float currentVoltage, float current_T) {

    float alpha_current=0.0, alpha_t=0.0;
    int16_t Temp_CO=0;
    float Tempcmp_CO=0.0f;
    float CO_PPM=0.0f;
    float Volt_REF1PPM=0.0;

    if(currentVoltage == 0.0f ||
        current_T == 0.0f ){
        return -1.0f;
    }

    // if calibration not done, ppm value won't be calculated. This check is very important so as to getting invalid output due to division by 'Zero'.
    if((mapCalibrationSensorValueInfo[VMP_CO_ALPHA_T] == 0)) {
        return -1.0f;
    }

    // For precision we have stored it in another map.
    Volt_REF1PPM = mapCalibrationSensorValueInfo[VMP_CO_REF1];
    
    // Also, since we have saved the SF for 20 deg, we now have to use it for ambient temperature, so multiply it with the factor to bring the SF for ambient temperature.
    // In the datasheet, they have assumed that the calibration is done at 20 deg, which is not the case here.So, we are first dividing to go to 20deg, then multiply
    // To get the Alpha back at the ambient temperature.
    alpha_current = mapCalibrationSensorValueInfo[VMP_CO_ALPHA_T];
    Temp_CO = (int16_t)current_T;
    Tempcmp_CO = alpha_tempcompensate(Temp_CO);
    Serial.printf("Tempcomp =, %0.5f,",Tempcmp_CO);
    alpha_t = (alpha_current * Tempcmp_CO);
    Serial.printf("Alpha(temp compensated) =, %0.5f\r\n",alpha_t);

    // Reverse the denominator of above formula after compensating the alpha with temperature.
    // CO_PPM = ((currentVoltage - Volt_REF1PPM)/(alpha_t*470000*pow(10,-9))); // Rf is 470k ohms.
    CO_PPM = ((currentVoltage - Volt_REF1PPM)/(alpha_t));                      // Since the RGain is not known, we are using Voltage/PPM as SF (Alpha) and this is used to calculate the PPM Value.
    
    // Suppose the subtraction gives a negative value that means the current voltage is less than
    // Baseline value(0PPM) and it's not correct.So the value is made 'ZERO'.
    if(CO_PPM < 0.0) {   

        CO_PPM = 0.0f;
    }
    // CO is not Cross-Sensitive with any of the gases.So Cross-Sensitive calculations are not required.

    Serial.printf("CO(Zero Air): Voltage=, %0.5f, CO(Alpha): %0.5f, CO: Voltage=, %0.5f, CO_PPM=, %0.5f\r\n", Volt_REF1PPM, alpha_t, currentVoltage, CO_PPM);
    Serial.println();

    return CO_PPM;
    
}
    

