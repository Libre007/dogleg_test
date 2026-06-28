//
// Created by han on 22-7-1.
//

#ifndef BAER_ETHERCAT_MiniBoard_H
#define BAER_ETHERCAT_MiniBoard_H

#include "EthercatSlaveBase.h"
#include "ethercat.h"

#pragma pack(1)
struct MiniBoardData{
    uint64_t    hs;
    uint64_t    motor_1;
    uint64_t    motor_2;
    uint64_t    motor_3;
    uint64_t    motor_4;
    uint64_t    motor_5;
    uint64_t    motor_6;
    uint64_t    test_word_byte_8;
    uint32_t    can1_error_log;
    uint32_t    can2_error_log;
    uint32_t    test_word_byte_4;
    uint16_t    fsm;
    uint16_t    rec_error_can1;
    uint16_t    rec_error_can2;
    uint16_t    motor_status;
};

struct MiniBoardCommand{
    uint64_t    hs;
    uint64_t    motor_1;
    uint64_t    motor_2;
    uint64_t    motor_3;
    uint64_t    motor_4;
    uint64_t    motor_5;
    uint64_t    motor_6;
    uint32_t    test_word;
    uint16_t    control_word;
    uint16_t    motor_enable;
};
#pragma pack()

class MiniBoard: public EthercatSlaveBase{
public:
    MiniBoard(const std::string& name, const uint32_t address);

    MiniBoardData leg_data_;
    MiniBoardCommand leg_cmd_;

    void updateRead() override;
    void updateWrite() override;
};


#endif //BAER_ETHERCAT_MiniBoard_H
