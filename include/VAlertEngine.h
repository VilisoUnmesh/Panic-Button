#ifndef __V_ALERTENGINE_H__
#define __V_ALERTENGINE_H__

#include <map>
#include "VSingleAlertSetting.h"
#include "VDeviceModelSingleSensorInfo.h"
#include "VDelay.h"
#include "VDefines.h"
#include "VSensors.h"
#include <Arduino.h>

// #define AQI_PROCESSING_DELAY  (15*60*1000)  //@ 1 Hr to calculate the AQI data
// #define DAILY_AQI_PROCESSING_DELAY (1*60*1000) // @ 15 min daily calculaton of AQI data

#define AQI_PROCESSING_DELAY  (1*60*60*1000)  //@ 1 Hr to calculate the AQI data
#define DAILY_AQI_PROCESSING_DELAY (15*60*1000) // @ 15 min daily calculaton of AQI data

#define ALERT_PROCESSING_DELAY  (1*1000)       // @ 1 Sec(in MS)

//Don't set Alert trigger interval more than 30mints
#define ALERT_DELAY_NO2       (10*1000)
#define ALERT_DELAY_H2S       (10*1000)
#define ALERT_DELAY_O3        (10*1000)
#define ALERT_DELAY_SO2       (10*1000)
#define ALERT_DELAY_VOC       (10*1000)
#define ALERT_DELAY_CO        (10*1000)
#define ALERT_DELAY_NH3       (10*1000)
#define ALERT_DELAY_CO2       (10*1000)
#define ALERT_DELAY_HUM       (10*1000)         
#define ALERT_DELAY_LPG       (1*1000)      // @ 5 sec(in MS) interval
#define ALERT_DELAY_SMOKE     (5*1000)      // @ 5 sec(in MS) interval
#define ALERT_DELAY_PM1       (10*1000)
#define ALERT_DELAY_PM10      (10*1000)
#define ALERT_DELAY_PM25      (10*1000)
#define ALERT_DELAY_TEMP      (10*1000)      
#define ALERT_DELAY_NH3OD     (10*1000)
#define ALERT_DELAY_MRI       (10*1000) 
#define ALERT_DELAY_VRI       (10*1000) 
#define ALERT_DELAY_AQI       (10*1000)
#define ALERT_DELAY_CAQI      (10*1000)       
#define ALERT_DELAY_DEFAULT   (24*60*60*1000)

extern DELAY   objAlertDelay_TEMP;
extern DELAY   objAlertDelay_HUM;
extern DELAY   objAlertDelay_LPG;


struct alarm_settings{

    float lowCutoff;
    float highCutoff;

    bool isLowNull;
    bool isHighNull;
};

class ALERT_DELAY_COUNTER
{
protected:                // Access specifiers.
    int8_t countforTEMP;  // Data members.
    int8_t countforHUM;
    int8_t countforLPG;

    bool flagforTEMP;
    bool flagforHUMD;
    bool flagforLPG;

public:
    ALERT_DELAY_COUNTER() {  
        countforTEMP = 0;  // Constructor.
        countforHUM = 0;
        countforLPG = 0;

    }
    // Member functions or Methods.
    void setCounterforTrigger(String param) {

        if(param == VMP_TEMP) { // The first delay is immediate, and the subsequent ones are after 15 mins.
            countforTEMP ++;
            if(countforTEMP >= 1) {
                objAlertDelay_TEMP.setDelay(15*60*1000);

                // The Count should not overflow at all if ResetCounterforNoTrigger is not encountered for a long period of time eg. Hum in rainy season.
                if(countforTEMP == 100) {

                    countforTEMP = 0;
                }
            }
        }

        if(param == VMP_HUM) { // The first delay is immediate, and the subsequent ones are after 15 mins.
            countforHUM ++;
            if(countforHUM >= 1) {
                objAlertDelay_HUM.setDelay(15*60*1000);

                // The Count should not overflow at all if ResetCounterforNoTrigger is not encountered for a long period of time eg. Hum in rainy season.
                if(countforHUM == 100) {

                    countforHUM = 0;
                }
            }
        }

        if(param == VMP_LPG) { // The first delay is immediate, the next ones are 30 and 30 sec, the subsequent ones are after 15 mins.
            countforLPG ++;
            Serial.print("LPG COUNT: ");
            Serial.println(countforLPG);
            if(countforLPG == 1 || countforLPG == 2) {
                Serial.println("The delay has been set for 30 sec");
                objAlertDelay_LPG.setDelay(20*1000);
            }
            if(countforLPG >=3) {
                Serial.println("The delay has been set for 1 min");
                objAlertDelay_LPG.setDelay(1*60*1000); 
            }
            // The Count should not overflow at all if ResetCounterforNoTrigger is not encountered for a long period of time eg. Hum in rainy season.
            if(countforLPG == 100) {

                // We are hardcoding 3 as its continuous alerts hence it should satisfy the 15 mins condition. If gas is not present the counter
                // will be set back to zero and on detection again, it will satisfy the 30 sec condition.
                countforLPG = 3;
            }
        }


    }

    void ResetCounterforNoTrigger(String param) 
    {
        if(param == VMP_TEMP) {   // Reset the counter to 'zero'
            countforTEMP = 0;
        }

        if(param == VMP_HUM) {    // Reset the counter to 'zero'
            countforHUM = 0;
        }

        if(param == VMP_LPG) {    // Reset the counter to 'zero'
            countforLPG = 0;
        }

    }

    void setAlertFlagHIGH(String param)
    {
        if(param == VMP_TEMP) {   // Set the flag to true for TEMP
            flagforTEMP = true;
        }

        if(param == VMP_HUM) {    // Set the flag to true for HUMD
            flagforHUMD = true;
        }

        if(param == VMP_LPG) {    // Set the flag to true for LPG
            flagforLPG = true;
            setTriggerPinLow();
        }
    }

    void setAlertFlagLOW(String param)
    {
        if(param == VMP_TEMP) {   // Set the flag to false for TEMP
            flagforTEMP = false;
        }

        if(param == VMP_HUM) {    // Set the flag to false for HUMD
            flagforHUMD = false;
        }

        if(param == VMP_LPG) {    // Set the flag to false for LPG
            flagforLPG = false;
            setTriggerPinHigh();
        }
    }

    bool getAlertFlag(String param)
    {
        if(param == VMP_TEMP) {   // Get the flag for TEMP
            return flagforTEMP;
        }

        if(param == VMP_HUM) {    // Get the flag for HUMD
            return flagforHUMD;
        }

        if(param == VMP_LPG) {    // Get the flag for LPG
            return flagforLPG;
        }

        return false;
    }

};

String getAlertSettingsFromServer( std::map<String, String>& inMapConnectionInfo, 
                                        std::map<String, String>& inMapDeviceInfo,
                                        std::map<String, CVSingleAlertSetting>& inMapAlertSettings );

// String alert_handleAllActiveAlerts(std::map<String, String>& inMapConnectionInfo,
//                                 std::map<String, String>& inMapDeviceInfo,
//                                 std::map<String, CVSingleAlertSetting>& inMapAlertSettings,
//                                 std::map<String, double>& inMapSensorReadings,
//                                 String AlertTime,
//                                 String &retAlertTime,
//                                 String RTCStat );

String alert_handleAllActiveAlerts(std::map<String, String>& inMapConnectionInfo,
                         std::map<String, String>& inMapDeviceInfo,
                         std::map<String, CVSingleAlertSetting>& inMapAlertSettings,
                         std::map<String, double>& inMapSensorReadings,
                         std::map<String, CVDeviceModelSingleSensorInfo>& inMapDeviceModelSensorInfo,
                         String AlertTime,
                         String &retAlertTime,
                         String RTCStat );

String alert_handleAllActiveAlerts_LPG(std::map<String, CVSingleAlertSetting>& inMapAlertSettings,
                         float inLPGReading
                        );

String alert_handleAllActiveAlerts_for_Panic(std::map<String, String>& inMapConnectionInfo,
                         std::map<String, String>& inMapDeviceInfo,
                         std::map<String, CVSingleAlertSetting>& inMapAlertSettings,
                         std::map<String, CVDeviceModelSingleSensorInfo>& inMapDeviceModelSensorInfo,
                        bool inIsPanicButtonPressed);

void alert_initAlertSystem ();

String getParNameBasedOnType (String inParamNameType);
String getUnitsBasedOnParamtype( String inParamNameType);

void setDelayBasedOnType (String inParamNameType);
bool ifDelayExpired(String inParamNameType);

#endif // __V_ALERTSETTINGS_H__