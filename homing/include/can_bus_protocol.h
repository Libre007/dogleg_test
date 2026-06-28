//
// Created by han on 22-6-29.
//

#ifndef BAER_ETHERCAT_CAN_BUS_PROTOCOL_H
#define BAER_ETHERCAT_CAN_BUS_PROTOCOL_H

#include <cstdint>

#define miniboard_operation_mode 2 //1-servo, 2-torque_position_mix, 3-velocity

struct MotorStatus
{
    uint8_t id;
    double position;
    double velocity;
    double torque;
    //uint16_t motor_status_word;
    uint16_t motor_error_code;
    uint8_t mos_temperature;
    uint8_t rotor_temperature;
    uint8_t empty;
};

struct MotorConfig
{
    double p_min;
    double p_max;
    double v_min;
    double v_max;
    double t_min;
    double t_max;
    double kp_min;
    double kp_max;
    double kd_min;
    double kd_max;
    double ki_min;
    double ki_max;
};
//servo
void motor_pack_msg(uint8_t* buffer_out, double position_des, double velocity_des,
                    double kp_p_des, double kd_p_des, double kp_v_des, double kd_v_des, double ki_v_des, int motor_no);
//torque_position_mix
void motor_pack_msg(uint8_t* buffer_out, double position_des, double velocity_des,
                    double kp_p_des, double kd_p_des, double torque_des, int motor_no);
//velocity
void motor_pack_msg(uint8_t* buffer_out, double velocity_des,
                    double kp_v_des, double kd_p_des, double ki_v_des, int motor_no);

void do_motor_pack_msg(uint8_t* buffer_out, double position_des, double velocity_des,
                       double kp_p_des, double kd_p_des, double kp_v_des, double kd_v_des, double ki_v_des, double torque_des, int motor_no);

void motor_unpack_msg(uint8_t* buffer_in, int motor_no, MotorStatus& motor_status);
void init_motor_config();
#endif //BAER_ETHERCAT_CAN_BUS_PROTOCOL_H
