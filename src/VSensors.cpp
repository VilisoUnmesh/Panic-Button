#include <math.h>
#include "VSensors.h"
#include "VDefines.h"

#include <Wire.h>
#include <RTCx.h>           // DS1307 RTC
#include <SensirionI2CSht4x.h>

#include "VDeviceModelSensorInfo.h"
#include "VInformationManager.h"
#include "VSingleIndexComponentInfo.h"
#include "VCommunication.h"
#include "VDelay.h"
#include "VCalculation.h"
#include "VResponseParser.h"
// #include "VCmdLineInterface.h"
#include "VCompensation.h"
#include "VUtils.h"
#include "VCalibrationSensorCalculation.h"

TGS26XX Sensor2610;

#define MAX_ATTEMPT 10

void TGS26XX::increaseAttemptNo()
{
    if (noofAttempt < MAX_ATTEMPT)
    {
        noofAttempt++;
    }
}

void TGS26XX::resetAttemptNo()
{

    noofAttempt = 0;
}

bool TGS26XX::isMaxAttempt()
{
    if (noofAttempt >= MAX_ATTEMPT)
    {
        return true;
    }
    else
    {
        return false;
    }
}

extern esp32 buzzerState;
extern esp32 esp32State;

DELAY objHDCReadDelay;
DELAY objSHTReadDelay;

DELAY objLPGStartupDelay;
DELAY objLPGReadDelay;
DELAY objLPGTimer;

DELAY objLPGStableDelay;

// DELAY objReadSensorReadingDelay;

// TODO: Move this to Defines.h
// #define CCS811_ADDR 0x5B // Default I2C Address
// #define HDC2080_ADDR 0x40
// #define ADS1115_ADDR1 0x49 // ADDR is connected to VCC
// #define ADS1115_ADDR2 0x4a // ADDR is connected to SDA line
#define SHT41_ADDR 0x44
// #define SGP30_ADDR 0x58
// #define SGP40_ADDR 0x59
#define RTC_ADDR 0x68
// #define SPS30_ADDR 0x69
// #define SCD30_ADDR 0x61
// #define SCD41_ADDR 0x62

SENSOR_AVAILABILITY sensor;
SENSOR_DATA SensorValue;
// Create an object first to initialize slave address
                         // Initialize even serial2 for PMS Sensor in void setup() of .ino file.
SensirionI2CSht4x sht4x;                   // created object for sensirion SHT41

int readingCount = 0;  // Counter for number of readings
float sensorValue = 0;   // Variable to store sensor reading

// Stop reading sensor data when the Webpage ie.192.168.4.1 is opened.
extern bool isWebPageAccessed;

// Track the last state to avoid redundant updates
int lastEsp32State = -1;
bool lastTGS2610Availability = false;
int lastBuzzerState = -1;

extern std::map<String, long> mapSensorSanityInterval;                           // To avoid glitch in a Sensor.
extern std::map<String, CVDeviceModelSingleSensorInfo> mapDeviceModelSensorInfo; // Model Sensor Info Values that have been read by this device.
extern std::map<String, uint32_t> mapCalibrationInfo;
extern std::map<String, CVSingleAlertSetting> mapAlertSettings;
extern std::map<String, double> mapDeviceValues;                                 // Sensor Reading Values that have been read by this device.
extern std::map<String, double> mapCalibrationSensorValueInfo;
std::map<String, double> mapReferanceSesnorValueInfo;


// Define the pin for the buzzer
const int buzzerPin = 19; // Change to any available GPIO pin
const int OutputPin = 25; //Change to any available GPIO pin for the Dauva Output

const int NTCPin = 34;  // GPIO pin where NTC is connected
#define SERIES_RESISTOR 10000  // 10kΩ pull-down resistor
#define VREF 3.3 // ESP32 ADC Reference Voltage
#define ADC_MAX_VALUE 4095  // ESP32 12-bit ADC resolution

const double A = 0.001129148;   // thermistor equation parameters
const double B = 0.000234125;
const double C = 0.0000000876741; 

const int LPGPin = 33;

const double adcMax = 4095.0;
const double Vs = 3.3;

double R1 = 10000.0;   // voltage divider resistor value
double Beta = 3950.0;  // Beta value
double To = 298.15;    // Temperature in Kelvin for 25 degree Celsius
double Ro = 10000.0;   // Resistance of Thermistor at 25 degree Celsius

const int adcMaxValue = 4095; // Maximum ADC value (12-bit)
const float maxTempC = 150.0; // Maximum reasonable temperature (adjust as needed)
const float minTempC = -40.0; // Minimum reasonable temperature (adjust as needed)

float buffer_TEMP[BUFFER_SIZE];
float buffer_RH[BUFFER_SIZE];


float buffer_LPG[BUFFER_SIZE];
float buffer_LPG_RS[BUFFER_SIZE];

uint32_t writeTempIndex = 0;
uint32_t readTempIndex = 0;
uint32_t writeRhIndex = 0;
uint32_t readRhIndex = 0;

uint32_t writeLPGIndex = 0;
uint32_t readLPGIndex = 0;
uint32_t writeLPGRSIndex = 0;
uint32_t readLPGRSIndex = 0;

float alert_buffer_TEMP[ALERT_BUFFER_SIZE];
float alert_buffer_RH[ALERT_BUFFER_SIZE];

float alert_buffer_LPG[ALERT_BUFFER_SIZE];


uint32_t alert_writeTempIndex = 0;
uint32_t alert_readTempIndex = 0;
uint32_t alert_writeRhIndex = 0;
uint32_t alert_readRhIndex = 0;

uint32_t alert_writeLPGIndex = 0;
uint32_t alert_readLPGIndex = 0;

String LPG_Status;

uint16_t ReferanceCO2 = 0;
float getCO2tempt = 0.0f;
float CO2temp = 0.0f;
uint16_t currentCO2 = 0;
float TnewOffset = 0.0f;
float ToldOffset = 0.0f;
float ppm_NH3;
float ppm_H2S;
float PPM_CO;
float PPM_H2S;
float PPM_SO2;
float PPM_LPG;
float PPM_NO2;
float PPM_O3;
float PM03 = 0.0f;
float PM05 = 0.0f;
float PM1 = 0.0f;
float PM25 = 0.0f;
float PM10 = 0.0f;
uint16_t getCO2 = 0;
float getPM03 = 0.0f;
float getPM1 = 0.0f;
float getPM25 = 0.0f;
float getPM10 = 0.0f;
float temperature = 0, humidity = 0;
float gCurrentTemperatureValue = 0.0f;
float gCurrentHumidityValue = 0.0f;
float gCurrentVOCValue = 0.0f;
float gIdx_VRI = 0.0f;
float gIdx_MRI = 0.0f;

float FirstADSVoltage0 = 0.0;
float FirstADSVoltage1 = 0.0;
float FirstADSVoltage2 = 0.0;
float FirstADSVoltage3 = 0.0;
float SecondADSVoltage0 = 0.0;
float SecondADSVoltage2 = 0.0;
float SecondADSVoltage3 = 0.0;
int16_t FirstADSChannel0 = 0, FirstADSChannel1 = 0, FirstADSChannel2 = 0, FirstADSChannel3 = 0;
int16_t SecondADSChannel0 = 0, SecondADSChannel2 = 0, SecondADSChannel3 = 0;
uint16_t TVOC_base, eCO2_base;

// For NO2 Status.
String NO2Stat = "";
// For CO Status.
String COStat = "";
// For O3 Status.
String O3Stat = "";
// For H2S Status.
String H2SStat = "";
// For SO2 Status.
String SO2Stat = "";
// For LPG Status.
String LPGStat = "";

// Since there are two kinds of PM Sensors, the PM value will be retreived from the available sensor accordingly.
bool isSensirionPMConnected = false;
bool isErrorSensirionPM = false;

// Since there are two different versions of CO2 Sensors, the CO2 value will be retreived from the available sensor accordingly.
bool isSCD30CO2SensorConnected = false;
bool isSCD41CO2SensorConnected = false;

bool isSGP30SensorConnected = false;

float TemVal, HumVal = 0.0f;
bool CCSStatVal = false;
bool RTCStatVal = false;
bool CO2Stat = false;
bool HDCStatval = false;
bool SHTStatval = false;
String TempStatretVal = "";
String HumStatretVal = "";
String CCSStatretVal = "";
String NO2StatretVal = "";
String COStatretVal = "";
String O3StatretVal = "";
String H2SStatretVal = "";
String SO2StatretVal = "";
String PM03StatretVal = "";
String PM1StatretVal = "";
String PM25StatretVal = "";
String PM10StatretVal = "";
String CO2StatretVal = "";
String LPGStatretVal = "";
String RTCStatretVal = "";

#define VOLT_PER_ADC 0.0000625f // Vref/2^15 (2.048/32768)
// For TGS 2610(LPG SENSOR)
#define R17 1.0f                  // in KOhm (Please check Schematics)
#define R15 1.0f                  // in KOhm (Load Resistance)
#define R20 2.0f                  // in KOhm
#define FACTOR1 (R17 + R20) / R20 // Voltage Divider Rule.
// #define RL (R15 * (R17 + R20) / (R15 + R17 + R20))
#define RL 0.2f
// VOC Baseline
uint16_t CorrectedBaseline;
uint16_t CCSbaseLine;
uint8_t CCScount = 0;
double RS_2714 = 0.0;

float SHT_temperature;
float SHT_humidity;

bool Sensor_SHT41 = false;
bool Sensor_RTC = false;
bool LPG = true;

// Flag check whether the average of data values has been calculated or not.
bool isAverageSensorValuesCalcualted = false;

void scan_i2c_devices()
{
  Serial.println("\nI2C Scanner");
  String I2CDeviceAbsent = "";
  Wire.begin();
  byte address;
  int nDevices;
  Serial.println("Scanning...");
  nDevices = 0;
  for (address = 1; address < 127; address++)
  {
    Wire.beginTransmission(address);
    if (Wire.endTransmission() == 0)
    {
      Serial.print("I2C device found at address 0x");
      if (address < 16)
        Serial.print("0");
      Serial.println(address, HEX);
      
      if (address == SHT41_ADDR)
      {
        Sensor_SHT41 = true;
        Serial.println("Found SHT41!");
      }
      if (address == RTC_ADDR)
      {
        Serial.println("Found RTC!");
        Sensor_RTC = true;
      }
      nDevices++;
    }
  }
  Serial.printf("%d I2C devices found", nDevices);
  Serial.println();

  if (!Sensor_SHT41)
  {
    I2CDeviceAbsent = I2CDeviceAbsent + "SHT41, ";
  }
  if(!Sensor_RTC)
  {
    I2CDeviceAbsent = I2CDeviceAbsent + "RTC, ";
  }

  Serial.print(I2CDeviceAbsent);
  Serial.println("this I2C are not present.");
}

uint32_t getAbsoluteHumidity(float temperature, float humidity)
{
  // approximation formula from Sensirion SGP30 Driver Integration chapter 3.15
  const float absoluteHumidity = 216.7f * ((humidity / 100.0f) * 6.112f * exp((17.62f * temperature) / (243.12f + temperature)) / (273.15f + temperature)); // [g/m^3]
  const uint32_t absoluteHumidityScaled = static_cast<uint32_t>(1000.0f * absoluteHumidity);                                                                // [mg/m^3]
  return absoluteHumidityScaled;
}

void initRTCDS1307()
{

  Wire.begin();
  rtc.init();
  Serial.println("Autoprobing for a RTC...");
  if (rtc.autoprobe())
  {
    // Found something, hopefully a clock.
    Serial.print("Autoprobe found ");
    Serial.print(rtc.getDeviceName());
    Serial.print(" at 0x");
    Serial.println(rtc.getAddress(), HEX);
    RTCStatVal = true;
  }
  else
  {
    // Nothing found at any of the addresses listed.
    Serial.println("No RTCx found, check I2C");
    RTCStatVal = false;
  }
  // Enable the battery backup. This happens by default on the DS1307
  // but needs to be enabled on the MCP7941x.
  rtc.enableBatteryBackup();
  // rtc.clearPowerFailFlag();
  // Ensure the oscillator is running.
  rtc.startClock();
  rtc.setSQW(RTCx::freq32768Hz); // This is the frequency of the crystal too.
}

void initSHT41forTH()
{
  Wire.begin();
  sht4x.begin(Wire);
  Serial.println("SHT41 sensor detected...");
  uint32_t serialNumber;
  uint16_t error;
  char errorMessage[256];

  error = sht4x.serialNumber(serialNumber);
  if (error)
  {
    Serial.print("Error trying to execute serialNumber(): ");
    errorToString(error, errorMessage, 256);
    Serial.println(errorMessage);
  }
  else
  {
    Serial.print("Serial Number of SHT41 Temp and Humi Sensor: ");
    Serial.println(serialNumber);
  }
  SHTStatval = true;
  sensor.setSHTStatus(false);
  objSHTReadDelay.setDelay(SHT_SAMPLING_DELAY + 500); // set higher delay compare to sampling delay
}

void initialiseLPG()
{
  sensor.setTGS2610Status(false);
  objLPGStartupDelay.setDelay(LPG_STARTUP_DELAY);
  // Initialize the buzzer pin as an output
  pinMode(buzzerPin, OUTPUT);
  digitalWrite(buzzerPin, LOW); 

  pinMode(OutputPin, OUTPUT);
  digitalWrite(OutputPin, HIGH);

  pinMode(NTCPin, INPUT);

}

void sensor_initAllSensors()
{
  // As same I2C bus is used by multiple sensors, so initialization of Bus is only one
  // time and at the begining.
  Wire.begin();
  scan_i2c_devices();

  if (Sensor_SHT41)
  {
    initSHT41forTH();
  }

  initRTCDS1307();

  if(LPG)
  {
    initialiseLPG();
  }

}

uint8_t isSHT41DataAvailable()
{
  if (Sensor_SHT41)
  {
    if (!sensor.isSHTReady())
    {
      if (objSHTReadDelay.isTimeOut())
      {
        sensor.setSHTStatus(true);
        Serial.println("Now SHT41 is available for interaction...");
      }
    }
  }
  return sensor.isSHTReady();
}

bool isTGS2610Available()
{
  if (!sensor.isTGS2610Ready())
  {
    if (LPG)
    {
      if (objLPGStartupDelay.isTimeOut())
      { // After 30 sec.

        sensor.setTGS2610Status(true);
        Serial.print("TGS2610 is now ready for interaction, ADC(@ 20degC & 65%): ");
        Serial.println();

        if ((mapCalibrationSensorValueInfo[VMP_LPG_MAX] == 0))
        {
            Serial.println("As there is no Calibration Value");
            objLPGStableDelay.setDelay(LPG_STABLE_DELAY);
        }

      }
    }
  }
  return sensor.isTGS2610Ready();
}

float getLPGReadings()
{

  float RS_F2610 = 0.0, RS_2610Temp = 0.0, RS_2610Hum = 0.0, RS_THComp = 0.0, Temp = 0.0f, Hum = 0.0f;
  float volt_R20 = 0.0, volt_R15 = 0.0;

  // SecondADSChannel3 = AdsSecond.readADC_SingleEnded(3); // Voltage is read from channel THREE of ADS1115 for LPG.
  SecondADSChannel3 = analogRead(LPGPin);
  // SecondADSChannel3 = 100;

  if (SecondADSChannel3 > 0)
  {
    volt_R20 = (SecondADSChannel3/ 4095.0f) * 3.3f; // Convert ADC value to voltage (0-3.3V)
    Serial.printf("V(R20) = %0.4f\r\n", volt_R20);
    volt_R15 = volt_R20 * FACTOR1; // VRL or Voltage across the Load resistance.

    RS_F2610 = (float)RL * ((5.0f / volt_R20) - 1.0f); // RS value of the LPG sensor.

    if (Sensor_SHT41)
    {
      uint16_t error;
      char errorMessage[256];

      error = sht4x.measureHighPrecision(Temp, Hum);

      if (error)
      {
        Serial.print("Error trying to execute measureHighPrecision(): ");
        errorToString(error, errorMessage, 256);
        Serial.println(errorMessage);
      }
      else
      {
        RS_2610Temp = LPG_getRSAt20degC(RS_F2610, Temp);
        RS_2610Hum = LPG_getRSAt65percentRH(RS_F2610, Hum);
      }
    }
    else
    {
      if(sensor_getNTCTemp(Temp))
      {
        Serial.println("Temperature is read from NTC");
        Serial.printf("Temperature: %0.2f\r\n", Temp);
        Serial.println();

        RS_2610Temp = LPG_getRSAt20degC(RS_F2610, Temp);
      }
    }

    // Calculate the difference between the Raw RS and the compensated RS.
    RS_THComp = CalculateCompensatedRS(RS_F2610, RS_2610Temp, RS_2610Hum);

    Serial.printf("V(R20) =, %0.4f,", volt_R20);
    Serial.printf("V(R15) =, %0.3f,", volt_R15);
    Serial.printf("RS(Raw) =, %0.3f,", RS_F2610);
    Serial.printf("RS(TempCompensated) =, %0.3f,", RS_2610Temp);
    Serial.printf("RS(HumCompensated) =, %0.3f,", RS_2610Hum);
    Serial.printf("RS(TempHumCompensated) =, %0.3f,", RS_THComp);
    Serial.println();
  }
  else
  {
    Serial.println("Negative value obtained from TGS 2610");
    LPGStat = CALIB_SENSOR_NEGATIVE_VOLTAGE_VAL;
  }

  // return RS_THComp;
  return RS_F2610;
}

float calculateMaxRsforLPG(float currentLPG)
{

  String strCalibSensorMapStat = "";

  float return_value = 0.0f;

  // If calibration not done. This check is very important so as to getting invalid output due to division by 'Zero'.
    if ((mapCalibrationSensorValueInfo[VMP_LPG_MAX] == 0))
    {
        return_value = -1.0f;

        // Serial.println("As there is no Calibration Value there is no need of Calculation factor");
        if(objLPGStableDelay.isTimeOut())
        {
          mapCalibrationSensorValueInfo[VMP_LPG_MAX] = mapReferanceSesnorValueInfo[VMP_TEMP_LPG_MAX];
          strCalibSensorMapStat = writeCalibDoubleValuesToFile(mapCalibrationSensorValueInfo);
          CheckWriteToCalibrationSensorMapStatus(strCalibSensorMapStat);

          Serial.println("\033[93mStable Value of the LPG is Stored!!!!\033[0m");
          return_value = 3.0f;
        }
    }

    // If Max RS of the Sensor is not Store at intial stage . This Check is very important so as to getting invalue input
  if (mapReferanceSesnorValueInfo[VMP_TEMP_LPG_MAX] == 0)
  {
    if((mapCalibrationSensorValueInfo[VMP_LPG_MAX] != 0))
    {
      mapReferanceSesnorValueInfo[VMP_TEMP_LPG_MAX] = mapCalibrationSensorValueInfo[VMP_LPG_MAX];
      Serial.println("\033[93mMax RS Value is copied to Temporary RS!!!!\033[0m");
    }
    else if((mapCalibrationSensorValueInfo[VMP_LPG_MAX] == 0))
    {
      mapReferanceSesnorValueInfo[VMP_TEMP_LPG_MAX] = currentLPG;
      Serial.println("\033[93mCurrent RS Value is copied to Temporary RS!!!!\033[0m");
    }
    
    return_value = 0.0f;
  }
  else
  {
    float limit_Rs = mapReferanceSesnorValueInfo[VMP_TEMP_LPG_MAX] * 1.0125;
    Serial.printf("\033[96mLimit for the storing next Rs is %f\033[0m", limit_Rs);
    Serial.println();
    Serial.println();

    if (limit_Rs < currentLPG)
    {
        Sensor2610.increaseAttemptNo();
        if (Sensor2610.isMaxAttempt())
        {
            Serial.println("Updated the RS Value in the Absence of the Calibration Value.");
            mapReferanceSesnorValueInfo[VMP_TEMP_LPG_MAX] = currentLPG;
            return_value = 2.0f;
            Sensor2610.resetAttemptNo();
        }
    }
    else if (limit_Rs > currentLPG)
    {
        // Ignore the step keep for the updated
        return_value = 1.0f;
    }
  }

  return return_value;

}

// Calculate PPM after Temp & RH compensation
// Output return is in LEL
float LPG_calculatePPM(float currentRSNH3)
{
    float maxRSLPG = 0.0f;

    float ppm = 0.0f, LEL_LPG = 0.0f;

    float RS_Ratio = 0.0f;

    if (currentRSNH3 == 0.0f)
    {
        return -1.0f;
    }

    // If calibration not done. This check is very important so as to getting invalid output due to division by 'Zero'.
    if ((mapReferanceSesnorValueInfo[VMP_TEMP_LPG_MAX] == 0))
    {
        return -1.0f;
    }

    maxRSLPG = mapReferanceSesnorValueInfo[VMP_TEMP_LPG_MAX];
    // maxRSLPG = 50;

    // Serial.print("Current RS: ");
    // Serial.print(currentRSNH3);

    // Serial.print(", MAX RS: ");
    // Serial.print(maxRSLPG);

    RS_Ratio = currentRSNH3/(maxRSLPG / 14);

    // Serial.print(", Ratio RS/RO: ");
    // Serial.println(RS_Ratio);

    //       PPM                  RS/RO
    //       300                  3.25
    //       500                  2.35
    //       1000                 1.85
    //       2000                 1.15
    //       3000                 0.8
    //       4000                 0.7
    //       5000                 0.6
    float LPGFreshAirREFVal = 14.0;      //PPM for 300 Minimum Detection for the LPG TGS2610
    // Since we are not using pointes, we are simply saving the decimal precision by using another Map.
    // float NH3FirstPPMVal = mapCalibrationSensorValueInfo[NH3_PPM_REF1];
    float LPGFirstREFVal = 3.25;      //PPM for 300 Minimum Detection for the LPG TGS2610

    // Since we are not using pointers, we are simply saving the decimal precision by using another Map.
    float LPGSecondREFVal = 2.35;     //PPM for 500  Detection for the LPG TGS2610

    // Since we are not using pointers, we are simply saving the decimal precision by using another Map.
    // float NH3SecondPPMVal = mapCalibrationSensorValueInfo[NH3_PPM_REF2];
    float LPGThirdREFVal = 0.8;       //PPM for 3000  Detection for the LPG TGS2610

    // Since we are not using pointers, we are simply saving the decimal precision by using another Map.
    float LPGFourthREFVal = 0.6;      //PPM for 5000 Maximum Detection for the LPG TGS2610

    if(RS_Ratio >  LPGFreshAirREFVal)
    {
        ppm = 0.0f;
    }
    else if (RS_Ratio > LPGFirstREFVal && LPGFreshAirREFVal >= RS_Ratio)
    {
        ppm = -(27.90698 * RS_Ratio) + 390.69767
;
    }
    else if (RS_Ratio > LPGSecondREFVal && LPGFirstREFVal >= RS_Ratio)
    {
        ppm = -(222.22 * RS_Ratio) + 1022.2;
    }
    else if(RS_Ratio > LPGThirdREFVal && LPGSecondREFVal >= RS_Ratio )
    {
        ppm = (-647.3557164802 * RS_Ratio * RS_Ratio * RS_Ratio) + (3820.4959403117 * RS_Ratio * RS_Ratio) - (8441.1070879966 * RS_Ratio) + 7639.2143954357;
    }
    else if(RS_Ratio > LPGFourthREFVal && LPGThirdREFVal >= RS_Ratio )
    {
        ppm = -(10000 * RS_Ratio) + 11000;
    }
    else if( LPGFourthREFVal > RS_Ratio)
    {
        ppm = 5000.0f;
    }

    LEL_LPG = ppm/500;

    // Serial.print("LPG in PPM: ");
    // Serial.print(ppm);

    Serial.printf("\033[1mLPG: RS=%0.4f, RO=%0.4f, RS/RO=%0.4f, RS(MAX)=%0.4f, (LPG)PPM=%0.4f, (LPG)LEL=%0.4f % \r\n\033[0m",
                   currentRSNH3, maxRSLPG / 14, RS_Ratio, maxRSLPG, ppm,  LEL_LPG);
                  
    Serial.println();

    // Serial.printf("\033[1mLPG: RS(%0.2fPPM)=%0.4f, RS(%0.2fPPM)=%0.4f, RS(%0.2fPPM)=%0.4f, RS(%0.2fPPM)=%0.4f, RS(Compensated)=%0.4f, (NH3)PPM=%0.4f\r\n\033[0m",
    //               NH3FirstPPMVal, rs_REF1, NH3SecondPPMVal, rs_REF2, NH3ThirdPPMVal, rs_REF3, NH3FourthPPMVal, rs_REF4, currentRSNH3, ppm);
                  
    // Serial.println();

    return LEL_LPG;
}

// Get readings from all sensors
String sensor_getSensorReadings(std::map<String, double> &inMapSensorReadings)
{

  float lflCurrentTemperatureValue = 0.0f, lflCurrentHumidityValue = 0.0f, HDCTempCalc = 0.0f, HDCHumCalc = 0.0f;
  uint8_t temp_cali = 0, hum_cali = 0;

  // Get the actual Temperature and Humidity for proper accuracy.
  if (Sensor_SHT41)
  {
    sht4x.measureHighPrecision(HDCTempCalc, HDCHumCalc);
  }

  // delay of 400 ms so that the sensor data is not read immediately so we don't get data unavailable error.
  delay(400);

  // ForLPG , get the readings first
  if (isTGS2610Available())
  {
    // float random_LPG_Reading = random_Reading();
    // Serial.print("LPG Random Reading; ");
    // Serial.println(random_LPG_Reading);
    float LPG_Reading = (float)getLPGReadings();

    // Save current compensated RS into a circular buffer for filtering.
    buffer_LPG_RS[writeLPGRSIndex] = LPG_Reading;
    writeLPGRSIndex = ((writeLPGRSIndex + 1) % BUFFER_SIZE);

    calculateMaxRsforLPG(LPG_Reading);

    float PPM_LPG = LPG_calculatePPM(LPG_Reading);

    // LPG_Status = alert_handleAllActiveAlerts_LPG(mapAlertSettings, LPG_Reading);
    LPG_Status = alert_handleAllActiveAlerts_LPG(mapAlertSettings, PPM_LPG);
    // LPG_Status = alert_handleAllActiveAlerts_LPG(mapAlertSettings, random_LPG_Reading);

    // Read RS which is temperature and humidity compensated from TGS2610 and save into buffer.
    buffer_LPG[writeLPGIndex] = PPM_LPG;
    writeLPGIndex = ((writeLPGIndex + 1) % BUFFER_SIZE);
    // // Fill it in an alert buffer too.
    alert_buffer_LPG[alert_writeLPGIndex] = PPM_LPG;
    alert_writeLPGIndex = ((alert_writeLPGIndex + 1) % ALERT_BUFFER_SIZE);
  }

  
  if (Sensor_SHT41 && objSHTReadDelay.isTimeOut())
  {
    uint16_t error;
    char errorMessage[256];

    // delay(1000);

    error = sht4x.measureHighPrecision(SHT_temperature, SHT_humidity);
    if (error)
    {
      Serial.print("Error trying to execute measureHighPrecision(): ");
      errorToString(error, errorMessage, 256);
      Serial.println(errorMessage);
    }
    else
    {
      Serial.print("Temperature:");
      Serial.print(SHT_temperature);
      Serial.print("\t");
      Serial.print("Humidity:");
      Serial.println(SHT_humidity);

      // Save it into a circular buffer for filtering
      buffer_TEMP[writeTempIndex] = SHT_temperature;
      writeTempIndex = ((writeTempIndex + 1) % BUFFER_SIZE);
      // Fill it in an alert buffer too.
      alert_buffer_TEMP[alert_writeTempIndex] = SHT_temperature;
      alert_writeTempIndex = ((alert_writeTempIndex + 1) % ALERT_BUFFER_SIZE);

      // Save it into a circular buffer for filtering
      buffer_RH[writeRhIndex] = SHT_humidity;
      writeRhIndex = ((writeRhIndex + 1) % BUFFER_SIZE);
      // Fill it in an alert buffer too.
      alert_buffer_RH[alert_writeRhIndex] = SHT_humidity;
      alert_writeRhIndex = ((alert_writeRhIndex + 1) % ALERT_BUFFER_SIZE);
    }
  }

  // TODO, need to check the purpose of Sanity Interval
  if (mapSensorSanityInterval.find(VMP_TEMP) == mapSensorSanityInterval.end())
  {
    Serial.println("Last Sensor Data Sanity ignored Time is not present in mapSensorSanityInterval for Measured Param Temperature. Adding Current millis() in map.");

    // Note the current time (for the very first Time) in the sensor sanity for the MeasuredParam.
    mapSensorSanityInterval[VMP_TEMP] = millis();
  }

  if (mapSensorSanityInterval.find(VMP_HUM) == mapSensorSanityInterval.end())
  {
    Serial.println("Last Sensor Data Sanity ignored Time is not present in mapSensorSanityInterval for Measured Param Humidity. Adding Current millis() in map.");

    // Note the current time (for the very first Time) in the sensor sanity for the MeasuredParam.
    mapSensorSanityInterval[VMP_HUM] = millis();
  }
  delay(1000);
  return STATUS_SUCCESS;
}

// Task to control the buzzer based on flags (Level 1, 2, 3)
void BuzzerTask(void *parameter) {
  while (true) {

    if(buzzerState.getCurrentState() == ESP32_BUZZER_ALERT_ON)
    {
      #if defined(BUZZER)
        if(LPG_Status == LPG_ALERT_1 || LPG_Status == LPG_ALERT_2 || LPG_Status == LPG_ALERT_3 || LPG_Status == LPG_ALERT_4 || LPG_Status == ALERT)
        {
          digitalWrite(OutputPin, LOW);
        }
        else
        {
          digitalWrite(OutputPin, HIGH);
        }
      #endif

      if(LPG_Status == LPG_ALERT_1 || LPG_Status == ALERT)
      {
        digitalWrite(buzzerPin, HIGH); // Active buzzers only need HIGH/LOW to make sound
        vTaskDelay(800 / portTICK_PERIOD_MS);
        digitalWrite(buzzerPin, LOW); // Active buzzers only need HIGH/LOW to make sound
        vTaskDelay(800 / portTICK_PERIOD_MS);

      }
      else if(LPG_Status == LPG_ALERT_2)
      {
        digitalWrite(buzzerPin, HIGH); // Active buzzers only need HIGH/LOW to make sound
        vTaskDelay(500 / portTICK_PERIOD_MS);
        digitalWrite(buzzerPin, LOW); // Active buzzers only need HIGH/LOW to make sound
        vTaskDelay(500 / portTICK_PERIOD_MS);

      }
      else if(LPG_Status == LPG_ALERT_3)
      {
        digitalWrite(buzzerPin, HIGH); // Active buzzers only need HIGH/LOW to make sound
        vTaskDelay(200 / portTICK_PERIOD_MS);
        digitalWrite(buzzerPin, LOW); // Active buzzers only need HIGH/LOW to make sound
        vTaskDelay(200 / portTICK_PERIOD_MS);
      }
      else if(LPG_Status == LPG_ALERT_4)
      {
        digitalWrite(buzzerPin, HIGH); // Active buzzers only need HIGH/LOW to make sound     
      }
      else
      {
        // Serial.println("Buzzer OFF");
        digitalWrite(buzzerPin, LOW); // Active buzzers only need HIGH/LOW to make sound
      }
    }
    else
    { 
      digitalWrite(buzzerPin, LOW); // Active buzzers only need HIGH/LOW to make sound
      // digitalWrite(OutputPin, HIGH);
    }
    vTaskDelay(100 / portTICK_PERIOD_MS);  // Short delay between checks
  }
}

// Task to control the buzzer based on flags (Level 1, 2, 3)
void LEDTask(void *parameter) {
  while (true) {
    // Get the current ESP32 state and TGS2610 availability
    int currentState = esp32State.getCurrentState();
    int currentbuzzer = buzzerState.getCurrentState();
    bool tgs2610Available = isTGS2610Available();
    
    // Check if the state or TGS2610 availability has changed
    if (currentState != lastEsp32State || tgs2610Available != lastTGS2610Availability || currentbuzzer != lastBuzzerState) {
      // Update the last known states
      lastEsp32State = currentState;
      lastBuzzerState = currentbuzzer;
      lastTGS2610Availability = tgs2610Available;

      Serial.println("State Change for LED");
      // Set the LED color based on the current state and availability
      if (currentState == ESP32_WIFI_CONNECTED && tgs2610Available) {
        setSpecifiedIndicatorColorForLED(LED_COLOR_GREEN);
      } 
      else if (currentState == ESP32_BLUETOOTH_ENABLED && tgs2610Available) {
        setSpecifiedIndicatorColorForLED(LED_COLOR_BLUE);
      } 
      else if (currentState == ESP32_NON_IOT_MODE && tgs2610Available) {
        setSpecifiedIndicatorColorForLED(LED_COLOR_WHITE);
      } 
      else if (currentState == ESP32_MISSING_CONFIG || currentState == ESP32_BLUETOOTH_NOT_ENABLED) {
        setSpecifiedIndicatorColorForLED(LED_COLOR_RED);
      }
      else
      {
        Serial.println("No Condition, please Check the State of the LED");
      }
    }
    else
    {
      if (currentState == ESP32_WIFI_CONNECTED && !tgs2610Available) {
        setSpecifiedIndicatorColorForLED(LED_COLOR_GREEN);
        vTaskDelay(500 / portTICK_PERIOD_MS);
        setSpecifiedIndicatorColorForLED(LED_COLOR_BLACK);
        vTaskDelay(500 / portTICK_PERIOD_MS);
      }
      else if (currentState == ESP32_BLUETOOTH_ENABLED && !tgs2610Available) {
        setSpecifiedIndicatorColorForLED(LED_COLOR_BLUE);
        vTaskDelay(500 / portTICK_PERIOD_MS);
        setSpecifiedIndicatorColorForLED(LED_COLOR_BLACK);
        vTaskDelay(500 / portTICK_PERIOD_MS);
      }
      else if (currentState == ESP32_NON_IOT_MODE && !tgs2610Available) {
        setSpecifiedIndicatorColorForLED(LED_COLOR_WHITE);
        vTaskDelay(500 / portTICK_PERIOD_MS);
        setSpecifiedIndicatorColorForLED(LED_COLOR_BLACK);
        vTaskDelay(500 / portTICK_PERIOD_MS);
      }
      else if(currentState == ESP32_WIFI_CONNECTED && tgs2610Available && currentbuzzer == ESP32_BUZZER_ALERT_OFF)
      {
        setSpecifiedIndicatorColorForLED(LED_COLOR_GREEN);
        vTaskDelay(200 / portTICK_PERIOD_MS);
        setSpecifiedIndicatorColorForLED(LED_COLOR_BLACK);
        vTaskDelay(200 / portTICK_PERIOD_MS);
      }
      else if(currentState == ESP32_BLUETOOTH_ENABLED && tgs2610Available && currentbuzzer == ESP32_BUZZER_ALERT_OFF)
      {
        setSpecifiedIndicatorColorForLED(LED_COLOR_BLUE);
        vTaskDelay(200 / portTICK_PERIOD_MS);
        setSpecifiedIndicatorColorForLED(LED_COLOR_BLACK);
        vTaskDelay(200 / portTICK_PERIOD_MS);
      }
      else if (currentState == ESP32_NON_IOT_MODE && tgs2610Available && currentbuzzer == ESP32_BUZZER_ALERT_OFF) {
        setSpecifiedIndicatorColorForLED(LED_COLOR_WHITE);
        vTaskDelay(200 / portTICK_PERIOD_MS);
        setSpecifiedIndicatorColorForLED(LED_COLOR_BLACK);
        vTaskDelay(200 / portTICK_PERIOD_MS);
      }
      else
      {
        // Serial.println("No Condition, please Check the State of the LED(Continuous).");
      }
    }
    // Short delay before checking the state again
    vTaskDelay(100 / portTICK_PERIOD_MS);
  }
}

// // Task to control the buzzer based on flags (Level 1, 2, 3)
// void SensorReadTask(void *parameter) {

//   // Initialize all Sensors
//   sensor_initAllSensors();

//   // objReadSensorReadingDelay.setDelay(SENSOR_READING_DELAY);

//   while (true) {

//    #if defined(IOT)
//     if (!isWebPageAccessed)
//     {
//       if(objReadSensorReadingDelay.isTimeOut())
//       {
//         objReadSensorReadingDelay.setDelay(IOT_SENSOR_READING_DELAY);
//         // Get Sensor Readings..we might comment this too in calibration mode, for now let it be as it is.
//         sensor_getSensorReadings(mapDeviceValues);
//       }
//     }
//   #elif
//     if(objReadSensorReadingDelay.isTimeOut())
//     {
//       objReadSensorReadingDelay.setDelay(SENSOR_READING_DELAY);
//       // Get Sensor Readings..we might comment this too in calibration mode, for now let it be as it is.
//       sensor_getSensorReadings(mapDeviceValues);
//     }
//   #endif
//     // Short delay before checking the state again
//     vTaskDelay(100 / portTICK_PERIOD_MS);
//   }
// }

// // Task to control the buzzer based on flags (Level 1, 2, 3)
// void LEDTask(void *parameter) {
//   while (true) {
//     // Get the current ESP32 state and TGS2610 availability
//     int currentState = esp32State.getCurrentState();
//     int currentbuzzer = buzzerState.getCurrentState();
//     bool tgs2610Available = isTGS2610Available();
    
//     // Check if the state or TGS2610 availability has changed
//     if (currentState != lastEsp32State || tgs2610Available != lastTGS2610Availability || currentbuzzer != lastBuzzerState) {
//       // Update the last known states
//       lastEsp32State = currentState;
//       lastBuzzerState = currentbuzzer;
//       lastTGS2610Availability = tgs2610Available;

//       Serial.println("State Change for LED");
//       // Set the LED color based on the current state and availability
//       if (currentState == ESP32_WIFI_CONNECTED && tgs2610Available) {
//         setSpecifiedIndicatorColorForLED(LED_COLOR_GREEN);
//       } 
//       else if (currentState == ESP32_BLUETOOTH_ENABLED && tgs2610Available) {
//         setSpecifiedIndicatorColorForLED(LED_COLOR_BLUE);
//       } 
//       else if (currentState == ESP32_NON_IOT_MODE && tgs2610Available) {
//         setSpecifiedIndicatorColorForLED(LED_COLOR_WHITE);
//       } 
//       else if (currentState == ESP32_MISSING_CONFIG || currentState == ESP32_BLUETOOTH_NOT_ENABLED) {
//         setSpecifiedIndicatorColorForLED(LED_COLOR_RED);
//       }
//       else
//       {
//         Serial.println("No Condition, please Check the State of the LED");
//       }
//     }
//     else
//     {
//       if (currentState == ESP32_WIFI_CONNECTED && !tgs2610Available) {
//         setSpecifiedIndicatorColorForLED(LED_COLOR_GREEN);
//         vTaskDelay(500 / portTICK_PERIOD_MS);
//         setSpecifiedIndicatorColorForLED(LED_COLOR_BLACK);
//         vTaskDelay(500 / portTICK_PERIOD_MS);
//       }
//       else if (currentState == ESP32_BLUETOOTH_ENABLED && !tgs2610Available) {
//         setSpecifiedIndicatorColorForLED(LED_COLOR_BLUE);
//         vTaskDelay(500 / portTICK_PERIOD_MS);
//         setSpecifiedIndicatorColorForLED(LED_COLOR_BLACK);
//         vTaskDelay(500 / portTICK_PERIOD_MS);
//       }
//       else if (currentState == ESP32_NON_IOT_MODE && !tgs2610Available) {
//         setSpecifiedIndicatorColorForLED(LED_COLOR_WHITE);
//         vTaskDelay(500 / portTICK_PERIOD_MS);
//         setSpecifiedIndicatorColorForLED(LED_COLOR_BLACK);
//         vTaskDelay(500 / portTICK_PERIOD_MS);
//       }
//       else if(currentState == ESP32_WIFI_CONNECTED && tgs2610Available && currentbuzzer == ESP32_BUZZER_ALERT_OFF)
//       {
//         setSpecifiedIndicatorColorForLED(LED_COLOR_GREEN);
//         vTaskDelay(200 / portTICK_PERIOD_MS);
//         setSpecifiedIndicatorColorForLED(LED_COLOR_BLACK);
//         vTaskDelay(200 / portTICK_PERIOD_MS);
//       }
//       else if(currentState == ESP32_BLUETOOTH_ENABLED && tgs2610Available && currentbuzzer == ESP32_BUZZER_ALERT_OFF)
//       {
//         setSpecifiedIndicatorColorForLED(LED_COLOR_BLUE);
//         vTaskDelay(200 / portTICK_PERIOD_MS);
//         setSpecifiedIndicatorColorForLED(LED_COLOR_BLACK);
//         vTaskDelay(200 / portTICK_PERIOD_MS);
//       }
//       else if (currentState == ESP32_NON_IOT_MODE && tgs2610Available && currentbuzzer == ESP32_BUZZER_ALERT_OFF) {
//         setSpecifiedIndicatorColorForLED(LED_COLOR_WHITE);
//         vTaskDelay(200 / portTICK_PERIOD_MS);
//         setSpecifiedIndicatorColorForLED(LED_COLOR_BLACK);
//         vTaskDelay(200 / portTICK_PERIOD_MS);
//       }
//       else
//       {
//         // Serial.println("No Condition, please Check the State of the LED(Continuous).");
//       }
//     }
//     // Short delay before checking the state again
//     vTaskDelay(100 / portTICK_PERIOD_MS);
//   }
// }

float random_Reading()
{
  // For the first 20 readings, generate values below 20
  if (readingCount < 30) {
    sensorValue = random(10, 15);  // Random value between 0 and 19
    // sensorValue = 8;  // Random value between 0 and 19
  }
  else if (readingCount >= 30 && readingCount < 50) {
    sensorValue = random(5, 10);  // Random value between 0 and 19
    // sensorValue = 8;  // Random value between 0 and 19
  }
  else if (readingCount >= 50 && readingCount < 60) {
    // sensorValue = random(0, 5);  // Random value between 0 and 19
    sensorValue = 23;  // Random value between 0 and 19
  }
  else {
    // After 20 readings, generate values above 20
    sensorValue = random(21, 100);  // Random value between 21 and 99
  }

  if(readingCount > 80)
  {
    readingCount = 0;
  }

  // Print the sensor reading to the Serial Monitor
  Serial.print("Reading ");
  Serial.print(readingCount + 1);
  Serial.print(": ");
  Serial.println(sensorValue);

  readingCount++;  // Increment the reading counter

  return sensorValue;
}

/******************************* Functions related to Index Calculations. *****************************/

float getScoreForGivenValAndParams(float inflInputVal, float inflMinVal, float inflMinScore, float inflMaxVal, float inflMaxScore)
{

  // Slope, Constant and calculated Score.
  float m = 0;
  float c = 0;
  float y = 0; // If there are any errors in Score Calculations, the Score will be set to Zero.
  // Assign to variables for easier calculations.
  float flx1 = inflMinVal;
  float fly1 = inflMinScore;
  float flx2 = inflMaxVal;
  float fly2 = inflMaxScore;

  if (flx1 == flx2)
  {

    Serial.println("The minimum value and maximum value are equal so the Score cannot be calculated.");

    return y; // Don't proceed further. Send calculated Score as Zero.
  }

  // y = mx + c
  // Calculate Slope (m).
  m = (fly2 - fly1) / (flx2 - flx1);

  // Calcualte Constant (c).
  // y = mx + c
  // Therefore, c = y - mx
  c = fly1 - m * flx1;

  // y = mx + c
  y = m * inflInputVal + c;

  // If the calculated Score is less than the minimum Score then cap it to zero.
  // Otherwise if the calculated Score is greater than maximum Score then cap it to max Score.
  // Otherwise directly use the calculated score.
  float flScore = (y < inflMinScore) ? 0 : (y > inflMaxScore) ? inflMaxScore
                                                              : y;

  Serial.printf("Score for Individual Param %0.2f\r\n", flScore);

  return flScore;
}

// This function gets the most current values from the variables for each of the Parameters.
// Caution: We assume that the variables have been already filled when the function is called.
float getCurrentValueForParam(String instrParam)
{

  // Very small value which will never happen in our calculations.
  float retVal = FLOAT_INVALID_PARAM_VALUE;

  if (instrParam.equals(VMP_TEMP))
  {
    retVal = gCurrentTemperatureValue;
  }
  else if (instrParam.equals(VMP_HUM))
  {
    retVal = gCurrentHumidityValue;
  }
  else if (instrParam.equals(VMP_CO2))
  {
    retVal = getCO2;
  }
  else if (instrParam.equals(VMP_PM1))
  {
    retVal = getPM1;
  }
  else if (instrParam.equals(VMP_PM25))
  {
    retVal = getPM25;
  }
  else if (instrParam.equals(VMP_PM10))
  {
    retVal = getPM10;
  }
  else if (instrParam.equals(VMP_CO))
  {
    retVal = PPM_CO;
  }
  else if (instrParam.equals(VMP_O3))
  {
    retVal = PPM_O3;
  }
  else if (instrParam.equals(VMP_H2S))
  {
    retVal = PPM_H2S;
  }
  else if (instrParam.equals(VMP_SO2))
  {
    retVal = PPM_SO2;
  }
  else if (instrParam.equals(VMP_SMOKE))
  {
    retVal = getPM03;
  }
  else if (instrParam.equals(VMP_VOC))
  {
    retVal = gCurrentVOCValue;
  }
  else
  {
    Serial.println("Invalid parameter [" + instrParam + "] specified.");
    retVal = FLOAT_INVALID_PARAM_VALUE;
  }

  return retVal;
}

String calculateIndexIfApplicableForParam(float &outflFinalIndex, String instrIndexParam,
                                          std::map<String, CVSingleIndexComponentInfo> &inmapIndexInfo, std::map<String, double> &inmapParamValuesIfApplicable)
{

  String lstrRetVal = STATUS_SUCCESS;
  float lflMinScore, lflMinScoreVal, lflMaxScore, lflMaxScoreVal;
  float lflAllIndexTotal = 0.0;
  float lflFinalIndex = 0.0;

  // We have generated a condition wherein if an empty map is passed through this function, that means the function is called in void loop,
  // where the map is made local and called periodically (hence empty). So if the map is empty, meaning, use real time Sensor Values so that Alert
  // Buffer can be filled. Otherwise, if map is filled meaning the function is called after calculating all Average Sensor Values (Hence the true or false condition).
  bool lbUseValueFromParamValueMap = inmapParamValuesIfApplicable.size() <= 0 ? false : true;

  float lflParameterValueForCalculation = 0.0f;
  String lstrMeasuredParam = "";
  CVSingleIndexComponentInfo lobjSingleIndexComponentInfo;

  std::map<String, CVSingleIndexComponentInfo>::iterator itIndexInfo;

  Serial.println("Calculating Index for Param [" + instrIndexParam + "].");

  int lnNoOfComponentsRequiredForIndexCalculation = inmapIndexInfo.size();

  if (lnNoOfComponentsRequiredForIndexCalculation <= 0)
  {

    Serial.println("Index calculation is not applicable for this Device or the Index information is empty/missing/invalid for this Index [" + instrIndexParam + "].");
    lstrRetVal = INDEX_INFO_MAP_EMPTY;
    return lstrRetVal;
  }

  // Start calculating individual indexes and start adding to AllIndexTotal.
  lflAllIndexTotal = 0.0;
  for (itIndexInfo = inmapIndexInfo.begin(); itIndexInfo != inmapIndexInfo.end(); itIndexInfo++)
  {

    lstrMeasuredParam = itIndexInfo->first; // Key is Measured Param
    lobjSingleIndexComponentInfo = itIndexInfo->second;

    Serial.println("Calculating Score for Individual Param [" + lstrMeasuredParam + "] used for calculating Index [" + instrIndexParam + "].");

    if (lbUseValueFromParamValueMap)
    {

      // Use Param Value from ParamValueMap.

      if (inmapParamValuesIfApplicable.find(lstrMeasuredParam) == inmapParamValuesIfApplicable.end())
      {
        Serial.println("Value is missing from the InputParamValueMap for parameter [" + lstrMeasuredParam + "].");
        lflParameterValueForCalculation = FLOAT_INVALID_PARAM_VALUE;
      }
      else
      {
        // Downcasting from double to float as the ParamValueMap contains 'double' values. // data.
        lflParameterValueForCalculation = (float)inmapParamValuesIfApplicable[lstrMeasuredParam];
      }
    }
    else
    {
      // If Param Value map doesn't have any values then directly use the current sensor values. // alerts
      lflParameterValueForCalculation = getCurrentValueForParam(lstrMeasuredParam);
    }

    if (lflParameterValueForCalculation <= FLOAT_INVALID_PARAM_VALUE)
    {
      Serial.println("Parameter Value Invalid for Param [" + lstrMeasuredParam + "] used for calculating [" + instrIndexParam + "].");
      lstrRetVal = REQUIRED_PARAM_VAL_FOR_INDEX_CALC_NOT_FOUND;
      return lstrRetVal;
    }
    else
    {

      lflMinScoreVal = itIndexInfo->second.getMinScoreVal();
      lflMinScore = itIndexInfo->second.getMinScore();
      lflMaxScoreVal = itIndexInfo->second.getMaxScoreVal();
      lflMaxScore = itIndexInfo->second.getMaxScore();

      // Small addtional check only for MRI.
      if (instrIndexParam.equals(VMP_MRI) && lstrMeasuredParam.equals(VMP_HUM) && lflParameterValueForCalculation < MIN_HUM_VALUE_REQD_FOR_MRI_CALC)
      {

        // Incase of MRI if the Humidity value is lesser than threshold (for eg. 75%), then set
        // the MRI Score to Zero irrespective of other Components values of the Index say in this case Temperature.
        lflFinalIndex = 0;

        Serial.println("Since Humidity Value is less than threshold (for eg. 75%), setting the MRI Score to Zero.");
        Serial.printf(("Final Index for [" + instrIndexParam + "] is %0.2f\r\n").c_str(), lflFinalIndex);

        outflFinalIndex = lflFinalIndex;

        // Don't process Index Components any further.
        return lstrRetVal;
      }

      // Calculate the Score for the Individual Index Component and add to all Index total.
      lflAllIndexTotal += getScoreForGivenValAndParams(lflParameterValueForCalculation, lflMinScoreVal, lflMinScore, lflMaxScoreVal, lflMaxScore);
    }
  }

  Serial.printf(("Total of all Scores for [" + instrIndexParam + "] is %0.2f\r\n").c_str(), lflAllIndexTotal);

  lflFinalIndex = lflAllIndexTotal / lnNoOfComponentsRequiredForIndexCalculation;

  Serial.printf(("Final Index for [" + instrIndexParam + "] is %0.2f\r\n").c_str(), lflFinalIndex);
  Serial.println();

  // Assign the final calculated Index to the output variable.
  outflFinalIndex = lflFinalIndex;

  return lstrRetVal;
}

// Initialize all Alert Buffers
void sensor_initAlertBuffers()
{
  uint32_t i;
  for (i = 0; i < ALERT_BUFFER_SIZE; i++)
  {
    alert_buffer_TEMP[i] = 0.0;
    alert_buffer_RH[i] = 0.0;
  }
}

void calculateAvgValue()
{
  // Calculate Avg Temp
  Serial.print("Calculating Avg Temp: ");
  SensorValue.setValue(TEMP_SENSOR, calculation_calAvgAfterFilter(buffer_TEMP, BUFFER_SIZE,
                                                                  writeTempIndex, readTempIndex));

  // Calculate Avg RH
  Serial.print("Calculating Avg RH: ");
  SensorValue.setValue(RH_SENSOR, calculation_calAvgAfterFilter(buffer_RH, BUFFER_SIZE,
                                                                writeRhIndex, readRhIndex));
  // Calculate Avg LPG
  Serial.print("Calculating Avg LPG: ");
  SensorValue.setValue(LPG_SENSOR, calculation_calAvgAfterFilter(buffer_LPG, BUFFER_SIZE,
                                                                 writeLPGIndex, readLPGIndex));

  // Calculate Avg LPG RS
  Serial.print("Calculating Avg LPG RS: ");
  SensorValue.setValue(LPG_RS_SENSOR, calculation_calAvgAfterFilter(buffer_LPG_RS, BUFFER_SIZE,
                                                                    writeLPGRSIndex, readLPGRSIndex));
}



void sensor_calculateNCollectReadings(std::map<String, double> &inMapSensorReadings)
{

  // Calculate Avg value of all sensor readings
  calculateAvgValue();

  // Initially clear the Map.Very Important step.Because we are sending old backup data too. We will require this while sending data after Alerts.
  // We are sending the 'Trigger Point' of Alerts along with the most recently calculated averaged out data.
  inMapSensorReadings.clear();
  
  // Copy LPG, if TGS2610 is ready
  if (isTGS2610Available())
  {
    inMapSensorReadings[VMP_LPG] = SensorValue.getValue(LPG_SENSOR);
    inMapSensorReadings[VMP_LPG_RAW] = SensorValue.getValue(LPG_RS_SENSOR);
  }

  if (isSHT41DataAvailable())
  {
    inMapSensorReadings[VMP_TEMP] = Signal_Decimal(SensorValue.getValue(TEMP_SENSOR));
    inMapSensorReadings[VMP_HUM] = Signal_Decimal(SensorValue.getValue(RH_SENSOR));
  }

  // Since Average Sensor Values have been calculated, the flag is made high to indicate this.
  isAverageSensorValuesCalcualted = true;
}

// These Average Values stored in class will be re-inserted into the map as old backup data can be stored and mix with alerts data if alerts are sent just
// prior to backlog. Hence clear the map again and insert the values so that alerts data won't be mismatched.
void sensor_reinsertAveragedOutValues(std::map<String, double> &inMapSensorReadings)
{

  // Initially clear the Map.Very Important step.Because we are sending old backup data too. We will require this while sending data after Alerts.
  // So the inMapSensorReadings map might be having old backlog data so clear the map initially and reinsert the values.
  // We are sending the 'Trigger Point' of Alerts along with the most recently calculated averaged out data.
  inMapSensorReadings.clear();

  // Copy LPG, if TGS2610 is ready
  if (isTGS2610Available())
  {
    inMapSensorReadings[VMP_LPG] = SensorValue.getValue(LPG_SENSOR);
    inMapSensorReadings[VMP_LPG_RAW] = SensorValue.getValue(LPG_RS_SENSOR);
  }

  // Copy TEMP & RH into MAP,
  if (isSHT41DataAvailable())
  {
    inMapSensorReadings[VMP_TEMP] = Signal_Decimal(SensorValue.getValue(TEMP_SENSOR));
    inMapSensorReadings[VMP_HUM] = Signal_Decimal(SensorValue.getValue(RH_SENSOR));
  }
}

bool sensor_getParamFromSHT41(float &temp, float &hum)
{

  sht4x.measureHighPrecision(temp, hum);

  return 1;
}

// bool sensor_getNTCTemp(float &temp)
// {
//   // Read raw ADC value (12-bit)
//   int adcValue = analogRead(NTCPin);

//   // Convert the ADC value to voltage (0 - 3.3V)
//   float voltage = (adcValue * VREF) / ADC_MAX_VALUE;

//   // Calculate thermistor resistance using the voltage divider formula
//   // float R_ntc = (SERIES_RESISTOR  * (VREF - voltage)) / voltage;
//   float R_ntc = (SERIES_RESISTOR * voltage) / (VREF - voltage);

//   // Check if the resistance value is within a reasonable range (optional)
//   if (R_ntc <= 0) {
//     Serial.println("Error: Invalid thermistor resistance!");
//     return 0;
//   }

//   // Convert the thermistor resistance to temperature using Steinhart-Hart Equation
//   float temperatureK = 1.0 / (A + B * log(R_ntc) + C * pow(log(R_ntc), 3));
//   float temperatureC = temperatureK - 273.15;  // Convert to Celsius

//   // // Check if the calculated temperature is within a valid range
//   // if (temperatureC < minTempC || temperatureC > maxTempC) {
//   //   Serial.println("Error: Temperature out of range!");
//   //   return 0;
//   // }

//   temp = temperatureC;
//   // Print the temperature to the Serial Monitor
//   // Print results
//   Serial.print("ADC: "); Serial.print(adcValue);
//   Serial.print(" | Voltage: "); Serial.print(voltage, 3);
//   Serial.print("V | Resistance: "); Serial.print(R_ntc, 1);
//   Serial.print("Ω | Temperature: "); Serial.print(temperatureC, 2);
//   Serial.println("°C");
// }

bool sensor_getNTCTemp(float &temp)
{
  double Vout, Rt = 0;
  double T, Tc, Tf = 0;

  double adc = 0;
 
  adc = analogRead(NTCPin);

  // Error check: Verify ADC value is within a valid range
  if (adc <= 0 || adc >= adcMaxValue) {
    Serial.println("Error: Invalid ADC reading. Sensor might be disconnected.");
    delay(1000);  // Wait 1 second before retrying
    return 0;
  }

  adc = ADC_LUT[(int)adc];

  Vout = adc * Vs/adcMax;
  Rt = R1 * Vout / (Vs - Vout);

  // Check if the resistance value is within a reasonable range (optional)
  if (Rt <= 0) {
    Serial.println("Error: Invalid thermistor resistance!");
    return 0;
  }

  T = 1/(1/To + log(Rt/Ro)/Beta);    // Temperature in Kelvin
  Tc = T - 273.15;                   // Celsius
  Tf = Tc * 9 / 5 + 32;              // Fahrenheit
  if (Tc > 0) Serial.println(Tc);

  temp = Tc;

  // Check if the calculated temperature is within a valid range
  if (Tc < minTempC || Tc > maxTempC) {
    Serial.println("Error: Temperature out of range!");
    return 0;
  }

  Serial.print("ADC: "); Serial.print(adc);
  Serial.print(" | Voltage: "); Serial.print(Vout, 3);
  Serial.print("V | Resistance: "); Serial.print(Rt, 1);
  Serial.print("Ω | Temperature: "); Serial.print(Tc, 2);
  Serial.println("°C");

  return 1;
}

void getSensorInfo(String &TempStatretVal, String &HumStatretVal,
                    String &LPGStatretVal, String &RTCStatretVal)
{

  double RS_NO2 = 0.0f;

  if (Sensor_SHT41)
  {
    sht4x.measureHighPrecision(TemVal, HumVal);
  }

  // Space to avoid confusion for Hardware Testing related SysOut.
  Serial.println();

  // Check Temperature Status First.
  if ((TemVal <= 0))
  {

    TempStatretVal = HSTATUS_NOT_OK;
    Serial.println("Temperature value from HDC2080 is either 0 or -40");
  }
  else
  {

    TempStatretVal = HSTATUS_OK;
    Serial.println("Temperature value from HDC2080 is OK.");
  }

  // Check Humidity Status Next.
  if ((HumVal <= 0))
  {

    HumStatretVal = HSTATUS_NOT_OK;
    Serial.println("Humidity value from HDC2080 is either 0 or some negative value");
  }
  else
  {

    HumStatretVal = HSTATUS_OK;
    Serial.println("Humidity value from HDC2080 is OK.");
  }

  // Check LPG Status Next.
  getLPGReadings();
  if (LPGStat == CALIB_SENSOR_NEGATIVE_VOLTAGE_VAL)
  {

    LPGStatretVal = HSTATUS_NOT_OK;
    Serial.println("Negative value obtained from LPG");
    LPGStat = "";
  }
  else
  {

    LPGStatretVal = HSTATUS_OK;
    Serial.println("Positive value obtained from LPG");
  }

  // Check RTC Status Next.
  if (!RTCStatVal)
  {

    RTCStatretVal = HSTATUS_NOT_OK;
    Serial.println("RTC not found.Check Hardware.");
  }
  else if (RTCStatVal)
  {

    RTCStatretVal = HSTATUS_OK;
    Serial.println("RTC found.");
  }
}


float *sensor_getBufferBasedOnType(String inParamNameType)
{

  if (inParamNameType.equals(VMP_HUM))
  {
    return alert_buffer_RH;
  }
  else if (inParamNameType.equals(VMP_LPG))
  {
    return alert_buffer_LPG;
  }
  else if (inParamNameType.equals(VMP_TEMP))
  {
    return alert_buffer_TEMP;
  }

  return 0;
}

uint32_t sensor_getWriteIndexBasedOnType(String inParamNameType)
{

  if (inParamNameType.equals(VMP_HUM))
  {
    return alert_writeRhIndex;
  }
  else if (inParamNameType.equals(VMP_LPG))
  {
    return alert_writeLPGIndex;
  }
  else if (inParamNameType.equals(VMP_TEMP))
  {
    return alert_writeTempIndex;
  }

  return 0;
}

uint32_t *sensor_getReadIndexBasedOnType(String inParamNameType)
{

  if (inParamNameType.equals(VMP_HUM))
  {
    return &alert_readRhIndex;
  }
  else if (inParamNameType.equals(VMP_LPG))
  {
    return &alert_readLPGIndex;
  }
  else if (inParamNameType.equals(VMP_TEMP))
  {
    return &alert_readTempIndex;
  }
  return nullptr;
}

void setTriggerPinHigh()
{
  if(digitalRead(OutputPin) != HIGH)
  {
    digitalWrite(OutputPin, HIGH);
  }
  else{
    Serial.println("Output Pin is already HIGH");
  }
}

void setTriggerPinLow()
{
  if(digitalRead(OutputPin) != LOW)
  {
    digitalWrite(OutputPin, LOW);
  }
  else
  {
    Serial.println("Output Pin is already LOW");
  }
}
