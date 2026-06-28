//
// Created by han on 22-6-29.
//

#include "can_bus_protocol.h"

#include <memory>
#include <unordered_map>

#define LIMIT_MIN_MAX(x,min,max) (x) = (((x)<=(min))?(min):(((x)>=(max))?(max):(x)))

std::unordered_map<int, MotorConfig> motor_config_dict;

uint16_t float_to_uint(double x, double x_min, double x_max, uint8_t bits)
{
    double span = x_max - x_min;
    double offset = x_min;

    return (uint16_t)((x - offset)*((double)((1 << bits) - 1)) / span);
}

double uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    /// converts unsigned int to float, given range and number of bit ///
    double span = x_max - x_min;
    double offset = x_min;
    return ((double)x_int)*span / ((double)((1 << bits) - 1)) + offset;
}

void motor_pack_msg(uint8_t* buffer_out, double position_des, double velocity_des,
                    double kp_p_des, double kd_p_des, double kp_v_des, double kd_v_des, double ki_v_des, int motor_no)//servo
{
    uint16_t p, v, kp_p, kd_p, kp_v, kd_v, ki_v;

    LIMIT_MIN_MAX(position_des, motor_config_dict[motor_no].p_min, motor_config_dict[motor_no].p_max);
    LIMIT_MIN_MAX(velocity_des, motor_config_dict[motor_no].v_min, motor_config_dict[motor_no].v_max);
    LIMIT_MIN_MAX(kp_p_des, motor_config_dict[motor_no].kp_min, motor_config_dict[motor_no].kp_max);
    LIMIT_MIN_MAX(kd_p_des, motor_config_dict[motor_no].kd_min, motor_config_dict[motor_no].kd_max);
    LIMIT_MIN_MAX(kp_v_des, motor_config_dict[motor_no].kp_min, motor_config_dict[motor_no].kp_max);
    LIMIT_MIN_MAX(kd_v_des, motor_config_dict[motor_no].kd_min, motor_config_dict[motor_no].kd_max);
    LIMIT_MIN_MAX(ki_v_des, motor_config_dict[motor_no].ki_min, motor_config_dict[motor_no].ki_max);

    p = float_to_uint(position_des, motor_config_dict[motor_no].p_min, motor_config_dict[motor_no].p_max, 16);
    v = float_to_uint(velocity_des, motor_config_dict[motor_no].v_min, motor_config_dict[motor_no].v_max, 8);
    kp_p = float_to_uint(kp_p_des, motor_config_dict[motor_no].kp_min, motor_config_dict[motor_no].kp_max, 8);
    kd_p = float_to_uint(kd_p_des, motor_config_dict[motor_no].kd_min, motor_config_dict[motor_no].kd_max, 8);
    kp_v = float_to_uint(kp_v_des, motor_config_dict[motor_no].kp_min, motor_config_dict[motor_no].kp_max, 8);
    kd_v = float_to_uint(kd_v_des, motor_config_dict[motor_no].kd_min, motor_config_dict[motor_no].kd_max, 8);
    ki_v = float_to_uint(ki_v_des, motor_config_dict[motor_no].ki_min, motor_config_dict[motor_no].ki_max, 8);

    buffer_out[0] = p >> 8;
    buffer_out[1] = p & 0xFF;
    buffer_out[2] = v & 0xFF;
    buffer_out[3] = kp_p & 0xFF;
    buffer_out[4] = kd_p & 0xFF;
    buffer_out[5] = kp_v & 0xFF;
    buffer_out[6] = kd_v & 0xFF;
    buffer_out[7] = ki_v & 0xFF;

}
void motor_pack_msg(uint8_t* buffer_out, double position_des, double velocity_des,
                    double kp_p_des, double kd_p_des, double torque_des, int motor_no)//torque_position_mix
{
    uint16_t p, v, kp_p, kd_p, t;

    LIMIT_MIN_MAX(position_des, motor_config_dict[motor_no].p_min, motor_config_dict[motor_no].p_max);
    LIMIT_MIN_MAX(velocity_des, motor_config_dict[motor_no].v_min, motor_config_dict[motor_no].v_max);
    LIMIT_MIN_MAX(kp_p_des, motor_config_dict[motor_no].kp_min, motor_config_dict[motor_no].kp_max);
    LIMIT_MIN_MAX(kd_p_des, motor_config_dict[motor_no].kd_min, motor_config_dict[motor_no].kd_max);
    LIMIT_MIN_MAX(torque_des, motor_config_dict[motor_no].t_min, motor_config_dict[motor_no].t_max);

    p = float_to_uint(position_des, motor_config_dict[motor_no].p_min, motor_config_dict[motor_no].p_max, 16);
    v = float_to_uint(velocity_des, motor_config_dict[motor_no].v_min, motor_config_dict[motor_no].v_max, 12);
    kp_p = float_to_uint(kp_p_des, motor_config_dict[motor_no].kp_min, motor_config_dict[motor_no].kp_max, 12);
    kd_p = float_to_uint(kd_p_des, motor_config_dict[motor_no].kd_min, motor_config_dict[motor_no].kd_max, 12);
    t = float_to_uint(torque_des, motor_config_dict[motor_no].t_min, motor_config_dict[motor_no].t_max, 12);

    buffer_out[0] = p >> 8;
    buffer_out[1] = p & 0xFF;
    buffer_out[2] = v >> 4;
    buffer_out[3] = ((v & 0xF) << 4) | (kp_p >> 8);
    buffer_out[4] = kp_p & 0xFF;
    buffer_out[5] = kd_p >> 4;
    buffer_out[6] = ((kd_p & 0xF) << 4) | (t >> 8);
    buffer_out[7] = t & 0xff;
}
void motor_pack_msg(uint8_t* buffer_out, double velocity_des,
                    double kp_v_des, double kd_p_des, double ki_v_des, int motor_no)//velocity
{
    uint16_t v, kp, kd = 0, ki;

    LIMIT_MIN_MAX(velocity_des, motor_config_dict[motor_no].v_min, motor_config_dict[motor_no].v_max);
    LIMIT_MIN_MAX(kp_v_des, motor_config_dict[motor_no].kp_min, motor_config_dict[motor_no].kp_max);
    //LIMIT_MIN_MAX(kd_p_des, motor_config_dict[motor_no].kd_min, motor_config_dict[motor_no].kd_max);
    LIMIT_MIN_MAX(ki_v_des, motor_config_dict[motor_no].ki_min, motor_config_dict[motor_no].ki_max);

    v = float_to_uint(velocity_des, motor_config_dict[motor_no].v_min, motor_config_dict[motor_no].v_max, 16);
    kp = float_to_uint(kp_v_des, motor_config_dict[motor_no].kp_min, motor_config_dict[motor_no].kp_max, 12);
    //kd = float_to_uint(kd_p_des, motor_config_dict[motor_no].kd_min, motor_config_dict[motor_no].kd_max, 12);
    ki = float_to_uint(ki_v_des, motor_config_dict[motor_no].ki_min, motor_config_dict[motor_no].ki_max, 12);

    buffer_out[0] = v >> 8;
    buffer_out[1] = v & 0xFF;
    buffer_out[2] = kp >> 4;
    buffer_out[3] = ((kp & 0xF) << 4) | (kd >> 8);
    buffer_out[4] = kd & 0xFF;
    buffer_out[5] = ki >> 4;
    buffer_out[6] = (ki & 0xF) << 4;
    buffer_out[7] = 0xAC;
}
void do_motor_pack_msg(uint8_t* buffer_out, double position_des, double velocity_des,
                       double kp_p_des, double kd_p_des, double kp_v_des, double kd_v_des, double ki_v_des, double torque_des, int motor_no)
{
#if (miniboard_operation_mode == 1)
    motor_pack_msg(buffer_out, position_des, velocity_des, kp_p_des, kd_p_des, kp_v_des, kd_v_des, ki_v_des, motor_no);
#elif (miniboard_operation_mode == 2)
    motor_pack_msg(buffer_out, position_des, velocity_des, kp_p_des, kd_p_des, torque_des, motor_no);
#else
    motor_pack_msg(buffer_out, velocity_des, kp_v_des, kd_p_des, ki_v_des, motor_no);
#endif
}

void motor_unpack_msg(uint8_t* buffer_in, int motor_no, MotorStatus& motor_status)
{
    int  p_int=0x00, v_int=0x00, t_int=0x00;
    uint8_t id = buffer_in[0]&0xff;
    p_int = (buffer_in[1] << 8)| (0x00ff & buffer_in[2]);
    v_int = (buffer_in[3] << 4) | ((0x00ff & buffer_in[4]) >> 4);
    t_int = ((buffer_in[4] & 0xF) << 8) | (0x00ff&buffer_in[5]);
    p_int &= 0x0000ffff; //16bit
    v_int &= 0x00000fff; //12bit
    t_int &= 0x00000fff; //12bit

    motor_status.position = uint_to_float(p_int,motor_config_dict[motor_no].p_min,
                                 motor_config_dict[motor_no].p_max,16);
    motor_status.velocity = uint_to_float(v_int,motor_config_dict[motor_no].v_min,
                                 motor_config_dict[motor_no].v_max,12);
    motor_status.torque = uint_to_float(t_int,motor_config_dict[motor_no].t_min,
                               motor_config_dict[motor_no].t_max,12);
    motor_status.id = buffer_in[0]&0xff;
    motor_status.motor_error_code = (buffer_in[6]<<8)|(0x00ff&buffer_in[7]);
    //motor_status.mos_temperature = buffer_in[6];
    //motor_status.rotor_temperature = buffer_in[7];

}

void init_motor_config()
{
    MotorConfig motor100_10{};
    motor100_10.p_min = -12.5;
    motor100_10.p_max = 12.5;
    motor100_10.v_min = -40;
    motor100_10.v_max = 40;//actual max speed = 30 rad/s
    motor100_10.t_min = -70;
    motor100_10.t_max = 70;
    motor100_10.kp_min = 0.0;
    motor100_10.kp_max = 250;
    motor100_10.kd_min = 0.0;
    motor100_10.kd_max = 50;
    motor100_10.ki_min = 0;
    motor100_10.ki_max = 0.05;

    MotorConfig motor100_20{};
    motor100_20.p_min = -12.5;
    motor100_20.p_max = 12.5;
    motor100_20.v_min = -40;
    motor100_20.v_max = 40;//actual max speed = 30 rad/s
    motor100_20.t_min = -136;
    motor100_20.t_max = 136;
    motor100_20.kp_min = 0.0;
    motor100_20.kp_max = 250;
    motor100_20.kd_min = 0.0;
    motor100_20.kd_max = 50;
    motor100_20.ki_min = 0;
    motor100_20.ki_max = 0.05;


    motor_config_dict[1] = motor100_20;
    motor_config_dict[2] = motor100_20;
    motor_config_dict[3] = motor100_20;
    motor_config_dict[4] = motor100_20;
    motor_config_dict[5] = motor100_20;
    motor_config_dict[6] = motor100_20;

    motor_config_dict[7] = motor100_20;
    motor_config_dict[8] = motor100_20;
    motor_config_dict[9] = motor100_20;
    motor_config_dict[10] = motor100_20;
    motor_config_dict[11] = motor100_20;
    motor_config_dict[12] = motor100_20;
}
