#ifndef __V_UTILS_H__
#define __V_UTILS_H__

#include <xxtea-iot-crypt.h>
#include <ArduinoJson.h>
#include <SPIFFS.h>

double Signal_Decimal(float value);
void initSPIFFS();
String encrypt(String PlainText);
String decrypt(String instrEncryptedContent);
void setSpecifiedIndicatorColorForLED(int inLEDColor);
void setLedRgbColor(int red_light_value, int green_light_value, int blue_light_value);
String connectToWifi(String instrSSID, String instrPass);
String ReadRTCTime(String &strRtcTimeDate, String &strRtcDate, String &strRtcTime);
void PrintRtcTime(String RtcDateTime, uint32_t &RTCUnixT);
void setRTCTimeFromUNIX(char *TimeVal);
void ViewClockError(char *ErrorVal);
void ReadDeviceIDAuthKey();
String GetStringPartAtSpecificIndex(String StringToSplit, char SplitChar, int StringPartIndex);
String getDeviceID();
time_t convertStringToTime(const char* timestamp);
int CheckPowerDownTime(String CurrentTimeLog, uint16_t AQIType);
String UpdateTimeStamp(String inLastTimeLog, int inaddingTime, uint16_t inAqiType);
String GetLastTimeLog(uint16_t inAQIType);

#endif //__V_UTILS_H__