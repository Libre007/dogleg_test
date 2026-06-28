//
// Created by han on 22-7-1.
//

#include "MiniBoard.h"
#include <cstring>

MiniBoard::MiniBoard(const std::string& name, const uint32_t address):
EthercatSlaveBase(name, address){}

void MiniBoard::updateRead()
{
    memcpy(&leg_data_, ec_slave[address_].inputs, sizeof(MiniBoardData));
}

void MiniBoard::updateWrite()
{
    memcpy(ec_slave[address_].outputs, &leg_cmd_, sizeof(MiniBoardCommand));
}