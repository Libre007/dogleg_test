//
// Created by han on 22-7-1.
//

#ifndef BAER_ETHERCAT_ElmoBoard_H
#define BAER_ETHERCAT_ElmoBoard_H

#include "EthercatSlaveBase.h"
#include "ethercat.h"

#pragma pack(1)
struct ElmoBoardData{

    uint16_t status_word;
    int8_t  operation_mode;
    int16_t actual_torque;
    int32_t actual_velocity;
};

struct ElmoBoardCommand{

    uint16_t control_word;
    int8_t operation_mode;
    int32_t target_velocity;
};
#pragma pack()

class ElmoBoard: public EthercatSlaveBase{
public:
    ElmoBoard(const std::string& name, const uint32_t address);

    ElmoBoardData elmo_data_;
    ElmoBoardCommand elmo_cmd_;

    void updateRead() override;
    void updateWrite() override;
};


#endif //BAER_ETHERCAT_ElmoBoard_H
