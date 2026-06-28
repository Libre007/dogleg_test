//
// Created by han on 22-7-1.
//

#ifndef BAER_ETHERCAT_EK3002_H
#define BAER_ETHERCAT_EK3002_H

#include "EthercatSlaveBase.h"
#include "ethercat.h"

#pragma pack(1)
struct EK3002Data{
    int16_t value1;
    int16_t value2;
};

#pragma pack()

class EK3002: public EthercatSlaveBase{
public:
    EK3002(const std::string& name, const uint32_t address);
    
    EK3002Data ek3002_data_;

    void updateRead() override;
    void updateWrite() override;
};


#endif //BAER_ETHERCAT_EK3002_H
