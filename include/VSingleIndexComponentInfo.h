#ifndef __V_SINGLEINDEXCOMPONENTINFO_H__
#define __V_SINGLEINDEXCOMPONENTINFO_H__

#include <Arduino.h>

class CVSingleIndexComponentInfo
{
private:
    float mflMinScore;
    float mflMaxScore;
    float mflMinScoreVal;
    float mflMaxScoreVal;

public:
    CVSingleIndexComponentInfo(); // No one should call default constructor, except stl map
    CVSingleIndexComponentInfo(const CVSingleIndexComponentInfo &inobjToCopy); // Copy Constructor
    CVSingleIndexComponentInfo &operator=(const CVSingleIndexComponentInfo &inobjRHS); // Assignment operator
    // Constructor for creating the object from numeric values
    CVSingleIndexComponentInfo(float inflMinScoreVal, float inflMinScore, float inflMaxScoreVal, float inflMaxScore );
    // Constructor for creating the object from string values
    CVSingleIndexComponentInfo(String instrMinScoreVal, String instrMinScore, String instrMaxScoreVal, String instrMaxScore);
    // Function to initialize CVSingleIndexComponent object from JSON String.
    // Returns false if there is any error during initialization.
    bool initializeObjectFromJsonString(String instrSingleIndexComponentJSONString);

    float getMinScore();
    float getMaxScore();
    float getMinScoreVal();
    float getMaxScoreVal();
    String toJsonString();



};


#endif // __V_SINGLEINDEXCOMPONENTINFO_H__