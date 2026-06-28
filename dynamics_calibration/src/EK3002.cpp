//
// Created by han on 22-7-1.
//

#include "EK3002.h"
#include <cstring>

EK3002::EK3002(const std::string& name, const uint32_t address):
EthercatSlaveBase(name, address){}

void EK3002::updateRead()
{
    memcpy(&ek3002_data_, ec_slave[address_].inputs, sizeof(EK3002Data));
}

void EK3002::updateWrite()
{
    //memcpy(ec_slave[address_].outputs, &elmo_cmd_, sizeof(EK3002Command));
    return;
}