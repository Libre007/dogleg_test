#include <iostream>
#include <fstream>
#include <sstream>
#include <unistd.h>
#include "rt_ethercat.h"
#include "ethercat.h"
#include "can_bus_protocol.h"
#include "matplotlibcpp.h"
#include "TrajectoryParameters.h"

#include "cmath"
#include <chrono>
#include "poll.h"

#include "map"
#include "string"
#include <termios.h> //PISOX中定义的标准接口
#include <signal.h>
#include <mutex>
#include <cstdlib>
#include <cstring>

#define NSEC_PER_SEC 1000000000
#define VECTOR_LEN 13000

namespace plt = matplotlibcpp;

enum {
   cmd_switch_off=1,
   cmd_zero,
   cmd_encoder,
   cmd_ready_switch_on,//中间状态，过渡使用
   cmd_switch_on,//上电
   cmd_op//发送数据
};
static uint16_t control_word = cmd_switch_off;
static std::mutex control_word_mux;

union Byte8
{
    uint64_t udata;
    uint8_t buffer[8];
};
Byte8 byte_8;

uint64_t hs = 0;
bool is_killed= false;
std::ofstream outfile;

std::vector<double> vec_time, vec_actual_pos1, vec_actual_pos2; 
std::vector<double> vec_target_pos1, vec_target_pos2, vec_torque1, vec_torque2, vec_vel1, vec_vel2;
TrajectoryParameters trajectoryParameters;
static OSAL_THREAD_HANDLE thread2;

static void add_timespec(struct timespec* ts, int64 addtime)
{
    int64 sec, nsec;

    nsec = addtime % NSEC_PER_SEC;
    sec = (addtime - nsec) / NSEC_PER_SEC;
    ts->tv_sec += sec;
    ts->tv_nsec += nsec;
    if (ts->tv_nsec > NSEC_PER_SEC)
    {
        nsec = ts->tv_nsec % NSEC_PER_SEC;
        ts->tv_sec += (ts->tv_nsec - nsec) / NSEC_PER_SEC;
        ts->tv_nsec = nsec;
    }
}

/* PI calculation to get linux time synced to DC time */
static void ec_sync(int64 reftime, int64 cycletime, int64* offsettime)
{
    static int64 integral = 0;
    int64 delta;
    /* set linux sync point 50us later than DC sync, just as example */
    delta = (reftime - 50000) % cycletime;
    if (delta > (cycletime / 2))
    {
        delta = delta - cycletime;
    }
    if (delta > 0)
    {
        integral++;
    }
    if (delta < 0)
    {
        integral--;
    }
    *offsettime = -(delta / 100) - (integral / 20);
}

static int64_t calcdiff_ns(struct timespec start, struct timespec end)
{
    int64_t tdiff;
    if(end.tv_nsec<start.tv_nsec)
    {
        tdiff = NSEC_PER_SEC * (int64_t)(end.tv_sec - 1 - start.tv_sec);
        tdiff += (end.tv_nsec + NSEC_PER_SEC- start.tv_nsec);
    }
    else
    {
        tdiff = NSEC_PER_SEC * (int64_t)(end.tv_sec - start.tv_sec);
        tdiff += (end.tv_nsec - start.tv_nsec);
    }
    return tdiff;
}
void i2bin(unsigned long long v, char* buf, int len) {
    if (0 == v) {
        memcpy(buf, "0", 2);
        return;
    }

    char* dst = buf + len - 1;
    *dst = '\0';

    while (v) {
        if (dst - buf <= 0) return;
        *--dst = (v & 1) + '0';
        v = v >> 1;
    }
    memcpy(buf, dst, buf + len - dst);
    return;
}
uint16_t state_machine(float t, uint16_t status)
{
    static uint16_t state_code = 0, current_state = 0, sub_state = 0;
    uint16_t y = 0;
    // char s[40];
    // i2bin(status, s, 40);
    // printf("status: %d\n",status);
    // printf("status: %s\n", s);
    if((status & 0x6f) == 0x27)
    {
        state_code = 5;//operation enabled
        //printf("operation enabled\n");
    }
    else if((status & 0x4f) == 0xf)
    {
        state_code = -2;//Fault reaction active
        //printf("Fault reaction active\n");
    }
    else if((status & 0x4f) == 0x40)
    {
        state_code = 2;//switch on disabled
        //printf("switch on disabled\n");
    }
    else if((status & 0x4f) == 8)
    {
        state_code = -3;//fault
        //printf("fault\n");
    }
    else if((status & 0x4f) == 0)
    {
        state_code = 1;//not ready to switch on
        //printf("not ready to switch on\n");
    }
    else if((status & 0x6f) == 0x21)
    {
        state_code = 3;//ready to switch on
       // printf("ready to switch on\n");
    }
    else if((status & 0x6f) == 0x23)
    {
        state_code = 4;//switch on
       // printf("switch on\n");
    }
    else if((status & 0x6f) == 0x07)
    {
        state_code = -1;//quick stop active
        //printf("quick stop active\n");
    }
    //printf("state_code: %d\n", state_code);
    //state = current_state;
    if (state_code >1 && t > 5)
    {
        if (current_state == 0)
        {
            y = 0x80;//for fault reset
            sub_state = sub_state + 1;
            if(sub_state == 11)
            {
                current_state = 1;
                sub_state = 0;
            }
        } 
        else if(current_state == 1)
        {
            y = 0x06;//for shutdown
            sub_state = sub_state + 1;
            if(sub_state == 11)
            {
                current_state = 2;
                sub_state = 0;
            }
        }
        else if(current_state == 2)
        {
            y = 0x07;//for switch on
            sub_state = sub_state + 1;
            if(sub_state == 11)
            {
                current_state = 3;
                sub_state = 0;
            }
        }
        else if(current_state == 3)
        {
            y = 0x0f;//for operation enable
            sub_state = sub_state + 1;
            if(sub_state == 11)
            {
                current_state = 4;
                sub_state = 0;
            }
        }
        else if(current_state == 4)
        {
            y = 0x0f;
        }
    }
    //printf("current_state: %d\n",current_state);
    return y;
}
OSAL_THREAD_FUNC run_main(void*)
{
    cpu_set_t mask;
    pthread_t thread;
    struct sched_param schedp;

    CPU_ZERO(&mask);
    CPU_SET(2, &mask);//绑定到2号cpu
    thread = pthread_self();
    pthread_setaffinity_np(thread, sizeof(mask), &mask);
    memset(&schedp, 0, sizeof(schedp));
    schedp.sched_priority = 30;//越大优先级越高
    sched_setscheduler(0, SCHED_FIFO, &schedp);

    outfile.open("../../data/data.csv");
    outfile<<"time"<<','<<"id"<<','<<"target_position"<<','<<"actual_position"<<','<<"actual_velocity"<<','<<"actual_torque"<<',';
                 outfile<<"id"<<','<<"target_position"<<','<<"actual_position"<<','<<"actual_velocity"<<','<<"actual_torque"<<std::endl;

    MiniBoard* drive = dynamic_cast<MiniBoard*>(slave_dict[0].get());

    control_word_mux.lock();
    control_word = cmd_ready_switch_on;
    control_word_mux.unlock();

    struct timespec ts, tnow, start;
    int64_t cycletime = 1000 * 1000;//ns
    int64_t toff = 0, diff, avg = 0, maxt = 0;//ns

    uint8_t data_buffer[8];
    
    std::vector<double>Q_des;
    Q_des.clear();

    // double q_des = 2;
    // double dq_des = 0;//从电机轴正对电机取正方向，力矩正方向和速度正方向相同，但是反馈帧的力矩=-1 * 实际力矩(厂家的bug)
    // double kp_p_des = 10;
    // double kd_p_des = 5;
    // double kp_v_des = 30;
    // double kd_v_des = 0;
    // double ki_v_des = 0.005;
    // double t_des = 0;

    // double q_des = 2;
    // double dq_des = 0;//从电机轴正对电机取正方向，力矩正方向和速度正方向相同，但是反馈帧的力矩=-1 * 实际力矩(厂家的bug)
    double kp_p_des = 20;//[0, 250]
    double kd_p_des = 5;// [0,50]
    double kp_v_des = 30;//[0,250]
    // double kd_v_des = 0;
    double ki_v_des = 0.005;//[0,05]
    double t_des = 0;

    double log_time, pre_time = 4;//ethercat建立通信的时间
    printf("===============================================================================\n");
    printf("ethercat setup_time=%.2f, single_cycle_time = %.2f\n", pre_time, trajectoryParameters.params[6]-trajectoryParameters.params[5]);

    clock_gettime(CLOCK_MONOTONIC, &start);
    clock_gettime(CLOCK_MONOTONIC, &ts);//系统启动至今的时间
    while (1)
    {   
        hs ++;
        add_timespec(&ts, cycletime + toff);
        // wait to cycle start 
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL);
        clock_gettime(CLOCK_MONOTONIC, &tnow);
        if (ec_slave[0].hasdc)
        {
            ec_sync(ec_DCtime, cycletime, &toff);// calulate toff to get linux time and DC synced
        }

        diff = calcdiff_ns(tnow, ts);//timing error
        avg = avg + (diff - avg)/hs;//abs?
        if (diff > maxt)
        {
            maxt = diff;
        }

        diff = calcdiff_ns(start, tnow);
        log_time = diff*1.0/NSEC_PER_SEC;
        if(log_time<pre_time)
        {
            Q_des.clear();
            Q_des.push_back(0);
            Q_des.push_back(0);
        }
        else
        {
            // Q_des.clear();
            // Q_des.push_back(0);
            // Q_des.push_back(0);
            trajectoryParameters.get_way_point(Q_des,log_time-pre_time);
            if(Q_des.size()!=trajectoryParameters.params[7])
            {
                printf("Q_des.size()=%d\n",Q_des.size());
                std::cout << "Error: waypoint generate fail" << std::endl;
                exit(1);
            }
        }

        /*drive control */
     // do_motor_pack_msg(data_buffer, q_des, dq_des, kp_p_des, kd_p_des, kp_v_des, kd_v_des, ki_v_des,     0, motor_no);//servo
     // do_motor_pack_msg(data_buffer, q_des, dq_des, kp_p_des, kd_p_des,        0,        0,        0, t_des, motor_no);//torque_position_mix
     // do_motor_pack_msg(data_buffer,     0, dq_des,        0,        0, kp_v_des,        0, ki_v_des,     0, motor_no);//velocity

      //do_motor_pack_msg(data_buffer,    q_des,       dq_des, kp_p_des, kd_p_des, kp_v_des,        0, ki_v_des,     0, motor_no);//servo
        do_motor_pack_msg(data_buffer, Q_des[0],            4, kp_p_des, kd_p_des, kp_v_des,        0, ki_v_des,     0,        1);//servo
        for (int i = 0; i < 8; ++i) {
            byte_8.buffer[i] = data_buffer[i];
        }
        drive->leg_cmd_.hs = hs;
        drive->leg_cmd_.motor_1 = byte_8.udata;

        do_motor_pack_msg(data_buffer, Q_des[1],            4, kp_p_des, kd_p_des, kp_v_des,        0, ki_v_des,     0,        2);//servo
        for (int i = 0; i < 8; ++i) {
            byte_8.buffer[i] = data_buffer[i];
        }
        drive->leg_cmd_.motor_2 = byte_8.udata;
        // printf("motor_1=%llx\n",byte_8.udata);
        // printf("motor_1=%lu\n",byte_8.udata);

        control_word_mux.lock();
        if(control_word == cmd_ready_switch_on)
        {
            control_word = cmd_switch_on;
        }
        else if(control_word == cmd_switch_on)
        {
            control_word = cmd_op;
        }
        control_word_mux.unlock();

        drive->leg_cmd_.control_word = control_word;

        rt_ethercat_set_command();
        rt_ethercat_run();//检查是否丢包
        rt_ethercat_get_data();

        if(hs%500==0)
        {
            printf("time:%f\n",log_time);
        }
        // logging...
        if((!is_killed)&&(log_time>pre_time))
        {
            outfile<<log_time-pre_time<<',';
            vec_time.push_back(log_time-pre_time);

            MotorStatus tmp_ms{};
            byte_8.udata = drive->leg_data_.motor_1;
            motor_unpack_msg(byte_8.buffer, 1, tmp_ms);
            outfile<<int32(tmp_ms.id)<<','<<Q_des[0]<<','<<tmp_ms.position<<','<<tmp_ms.velocity<<','<<-tmp_ms.torque<<','<<uint32(tmp_ms.motor_error_code)<<',';
            vec_target_pos1.push_back(Q_des[0]);
            vec_actual_pos1.push_back(tmp_ms.position);
            vec_torque1.push_back(-tmp_ms.torque);
            vec_vel1.push_back(tmp_ms.velocity);
            if(hs%500==0)
            {
                printf("joint1 pos:%.2f\n",tmp_ms.position);
            }

            byte_8.udata = drive->leg_data_.motor_2;
            motor_unpack_msg(byte_8.buffer, 2, tmp_ms);
            outfile<<int32(tmp_ms.id)<<','<<Q_des[1]<<','<<tmp_ms.position<<','<<tmp_ms.velocity<<','<<-tmp_ms.torque<<','<<uint32(tmp_ms.motor_error_code)<<',';
            vec_target_pos2.push_back(Q_des[1]);
            vec_actual_pos2.push_back(tmp_ms.position);
            vec_torque2.push_back(-tmp_ms.torque);
            vec_vel2.push_back(tmp_ms.velocity);

            if(hs%500==0)
            {
                printf("joint2 pos:%.2f\n",tmp_ms.position);
            }
        }
    }
}

void signal_callback(int sig)
{
    control_word = cmd_switch_off;
    is_killed = true;
    printf("program stop!\n");
}
void plot_results()
{
    plt::figure();
    plt::named_plot("target_position1", vec_time, vec_target_pos1);
    plt::named_plot("actual_position1", vec_time, vec_actual_pos1);
    plt::title("motor1_position");
    plt::legend();
    plt::save("motor1_position.png"); 

    plt::figure();
    plt::named_plot("target_position1", vec_time, vec_target_pos2);
    plt::named_plot("actual_position1", vec_time, vec_actual_pos2);
    plt::title("motor2_position");
    plt::legend();
    plt::save("motor2_position.png"); 

    plt::figure();
    plt::named_plot("motor1_torque", vec_time, vec_torque1);
    plt::named_plot("motor2_torque", vec_time, vec_torque2);
    plt::title("torque(Nm)");
    plt::legend();
    plt::save("torque.png");

    plt::figure();
    plt::named_plot("motor1_velocity", vec_time, vec_vel1);
    plt::named_plot("motor2_velocity", vec_time, vec_vel2);
    plt::title("velocity(rad/s)");
    plt::legend();
    plt::save("velocity.png");

   // plt::show();

}
void read_parameters()
{
	std::string fname = "../../other/trajectoryParameters_Dogleg.csv";
	std::ifstream csv_data(fname);

	if (!csv_data.is_open())
	{
		std::cout << "Error: opening file fail" << std::endl;
		exit(1);
	}
	else {
		std::string line;
		std::string word;
 
		std::istringstream sin;
		// 按行读取数据
        int rows = 0;
        int col = 0;
		while (getline(csv_data, line))
		{
            rows++;
			col = 0;
    
			sin.clear();
			sin.str(line);
			while (getline(sin, word, ','))
			{
                col++;
                if(col==1)
                {
                    trajectoryParameters.coefficient.push_back(std::stof(word));
                }
                else if(col==2)
                {
                    trajectoryParameters.params.push_back(std::stof(word));
                }
                std::cout<<std::stof(word)<<' ';
			}
            std::cout<<std::endl;
		}
		csv_data.close();
	}
}
int main() {
    
    init_motor_config();
    rt_ethercat_config();
    read_parameters();


    std::string if_name("eno1");
    rt_ethercat_init(if_name);

    osal_thread_create((void*)&thread2, 128000, (void*)&run_main, NULL);
    // osal_thread_create((void*)&thread3, stack64k*4, (void*)&scanKeyboard, NULL);  
    //run_main();
    signal(SIGINT, signal_callback);
    while(true) {
            if(!is_killed)
            {
                usleep(4000000);
                printf("running...\n");
            }
            else
            {
                usleep(10000);
                break;
            }
    }

    plot_results();
    outfile.close();
    ec_close();
    return 0;
}

