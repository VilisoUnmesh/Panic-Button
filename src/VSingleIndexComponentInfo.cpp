#include <ArduinoJson.h>
#include "VDefines.h"
#include "VSingleIndexComponentInfo.h"


// Default private constructor
CVSingleIndexComponentInfo::CVSingleIndexComponentInfo() 
{
    mflMinScore  = 0;
    mflMaxScore  = 0;
    mflMinScoreVal = 0;
    mflMaxScoreVal = 0;

}


// This Constructor may not be required
CVSingleIndexComponentInfo::CVSingleIndexComponentInfo(float inflMinScoreVal, float inflMinScore, float inflMaxScoreVal, float inflMaxScore ) 
{
    mflMinScore  = inflMinScore;
    mflMaxScore  = inflMaxScore;
    mflMinScoreVal = inflMinScoreVal;
    mflMaxScoreVal = inflMaxScoreVal;
}

CVSingleIndexComponentInfo::CVSingleIndexComponentInfo(String instrMinScoreVal, String instrMinScore, String instrMaxScoreVal, String instrMaxScore ) 
{
    // Remove leading and trailing spaces and convert to lower case to make comparison safer
    String lstrMinScore = instrMinScore;
    lstrMinScore.trim();
    lstrMinScore.toLowerCase();
    String lstrMaxScore = instrMaxScore;
    lstrMaxScore.trim();
    lstrMaxScore.toLowerCase();
    String lstrMinScoreVal = instrMinScoreVal;
    lstrMinScoreVal.trim();
    lstrMinScoreVal.toLowerCase();
    String lstrMaxScoreVal = instrMaxScoreVal;
    lstrMaxScoreVal.trim();
    lstrMaxScoreVal.toLowerCase();


    mflMinScore = instrMinScore.toFloat();
    mflMaxScore = instrMaxScore.toFloat();
    mflMinScoreVal = instrMinScoreVal.toFloat();
    mflMaxScoreVal = instrMaxScoreVal.toFloat();

}

// Copy constructor
CVSingleIndexComponentInfo::CVSingleIndexComponentInfo(const CVSingleIndexComponentInfo &inobjToCopy) 
{
    if (this != &inobjToCopy) // Prevent self assignment
    {
        mflMinScore = inobjToCopy.mflMinScore;
        mflMaxScore = inobjToCopy.mflMaxScore;
        mflMinScoreVal = inobjToCopy.mflMinScoreVal;
        mflMaxScoreVal = inobjToCopy.mflMaxScoreVal;
    }
}


// Assignment operator
CVSingleIndexComponentInfo& CVSingleIndexComponentInfo::operator=(const CVSingleIndexComponentInfo &inobjRHS) 
{
    if (this != &inobjRHS) // Prevent self assignment
    {
        mflMinScore = inobjRHS.mflMinScore;
        mflMaxScore = inobjRHS.mflMaxScore;
        mflMinScoreVal = inobjRHS.mflMinScoreVal;
        mflMaxScoreVal = inobjRHS.mflMaxScoreVal;
    }

    return *this;
}


// Function to initialize CVSingleSingleIndexComponent object from JSON String.
// Returns false if there is any error during initialization.
bool CVSingleIndexComponentInfo::initializeObjectFromJsonString(String instrSingleIndexComponentJSONString) 
{
    bool lbRetVal = true;

    String lstrMinScore = "";
    String lstrMinScoreVal = "";
    String lstrMaxScore = "";
    String lstrMaxScoreVal = "";

    float lflMinScore = 0.0f;
    float lflMinScoreVal = 0.0f;
    float lflMaxScore = 0.0f;
    float lflMaxScoreVal = 0.0f;

    DeserializationError err;
    DynamicJsonDocument docSingleIndexComponent(1024);
    JsonObject objJsonSingleIndexComponent;

    // Convert single param Index Component string to json object
    err = deserializeJson(docSingleIndexComponent, instrSingleIndexComponentJSONString);
    if (err) {
        Serial.print("Error while converting Single Param Index Component JSON String to JSON Document. Error: ");
        Serial.println(err.c_str());
        lbRetVal = false; // Indicate there is an Error.
        return lbRetVal;
    } else {
        objJsonSingleIndexComponent = docSingleIndexComponent.as<JsonObject>();
    }

    if( objJsonSingleIndexComponent.containsKey(INDEX_COMPONENT_MINSCOR) == false    || 
        objJsonSingleIndexComponent.containsKey(INDEX_COMPONENT_MINSCORVAL) == false ||
        objJsonSingleIndexComponent.containsKey(INDEX_COMPONENT_MAXSCOR) == false    ||
        objJsonSingleIndexComponent.containsKey(INDEX_COMPONENT_MAXSCORVAL) == false ||
        objJsonSingleIndexComponent[INDEX_COMPONENT_MINSCOR].isNull()  ||
        objJsonSingleIndexComponent[INDEX_COMPONENT_MINSCORVAL].isNull()  ||
        objJsonSingleIndexComponent[INDEX_COMPONENT_MAXSCOR].isNull()  ||
        objJsonSingleIndexComponent[INDEX_COMPONENT_MAXSCORVAL].isNull()  
    ) {  
            
        Serial.println( "Should not happen. Json for Index Components has missing attributes or attributes with null value.");
        lbRetVal = false; // Indicate there is an Error.
        return lbRetVal;
    }

    try {
        char *unconvertedMinScore = 0;
        char *unconvertedMinScoreVal = 0;
        char *unconvertedMaxScore = 0;
        char *unconvertedMaxScoreVal = 0;

        lstrMinScore = objJsonSingleIndexComponent[INDEX_COMPONENT_MINSCOR].as<String>();
        lstrMinScoreVal = objJsonSingleIndexComponent[INDEX_COMPONENT_MINSCORVAL].as<String>();
        lstrMaxScore = objJsonSingleIndexComponent[INDEX_COMPONENT_MAXSCOR].as<String>();
        lstrMaxScoreVal = objJsonSingleIndexComponent[INDEX_COMPONENT_MAXSCORVAL].as<String>();

        lflMinScore = strtof(lstrMinScore.c_str(), &unconvertedMinScore);
        lflMinScoreVal = strtof(lstrMinScoreVal.c_str(), &unconvertedMinScoreVal);
        lflMaxScore = strtof(lstrMaxScore.c_str(), &unconvertedMaxScore);
        lflMaxScoreVal = strtof(lstrMaxScoreVal.c_str(), &unconvertedMaxScoreVal);

        if( (unconvertedMinScore != 0 && unconvertedMinScore[0] != '\0') || 
            (unconvertedMinScoreVal != 0 && unconvertedMinScoreVal[0] != '\0') || 
            (unconvertedMaxScore != 0 && unconvertedMaxScore[0] != '\0') || 
            (unconvertedMaxScoreVal != 0 && unconvertedMaxScoreVal[0] != '\0') 
        ) {
            Serial.println("Should not happen. The Index Component attributes have invalid values.");
            lbRetVal = false;
            return lbRetVal;
        }

    } catch(...) {

        Serial.println("Should not happen. Error while converting Index Component attributes to float values.");
        lbRetVal = false;
        return lbRetVal;
    }

    // Intitialize this object using Assignment operator defined above.
    *this = CVSingleIndexComponentInfo(lflMinScoreVal, lflMinScore, lflMaxScoreVal, lflMaxScore);

    return lbRetVal;
}

float CVSingleIndexComponentInfo::getMinScore()
{
    return mflMinScore;
}

float CVSingleIndexComponentInfo::getMaxScore()
{
    return mflMaxScore;
}

float CVSingleIndexComponentInfo::getMinScoreVal()
{
    return mflMinScoreVal;
}

float CVSingleIndexComponentInfo::getMaxScoreVal()
{
    return mflMaxScoreVal;
}

String CVSingleIndexComponentInfo::toJsonString()
{
    String strRetJson = String("{") + 
                            "\"" + INDEX_COMPONENT_MINSCOR + "\": " +  String(mflMinScore, 2) + "," +
                            "\"" + INDEX_COMPONENT_MINSCORVAL + "\": " + String(mflMinScoreVal, 2)  + "," +
                            "\"" + INDEX_COMPONENT_MAXSCOR + "\": " + String(mflMaxScore, 2)  + "," +
                            "\"" + INDEX_COMPONENT_MAXSCORVAL + "\": " + String(mflMaxScoreVal, 2)  + 
                        "}";

    return strRetJson;
}