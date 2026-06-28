//
// Created by han on 22-7-1.
//

#include "ElmoBoard.h"
#include <cstring>

ElmoBoard::ElmoBoard(const std::string& name, const uint32_t address):
EthercatSlaveBase(name, address){}

void ElmoBoard::updateRead()
{
    memcpy(&elmo_data_, ec_slave[address_].inputs, sizeof(ElmoBoardData));
}

void ElmoBoard::updateWrite()
{
    memcpy(ec_slave[address_].outputs, &elmo_cmd_, sizeof(ElmoBoardCommand));
}