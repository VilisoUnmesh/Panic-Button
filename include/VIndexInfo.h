#ifndef __V_INDEXINFO_H__
#define __V_INDEXINFO_H__

#include<map>
#include <Arduino.h>
#include "VSingleIndexComponentInfo.h"
#include "VIndexInfo.h"



String getIndexComponentsForSpecifiedParamFromServer( std::map<String, String>& inMapConnectionInfo,
                                    std::map<String, String>& inMapDeviceInfo,
                                    std::map<String, CVSingleIndexComponentInfo>& inMapIndexInfo,
                                    String lstrParam );


#endif // __V_INDEXINFO_H__