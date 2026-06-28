#include <iostream>
#include <fstream>
#include <unistd.h>
#include "rt_ethercat.h"
#include "ethercat.h"
#include "can_bus_protocol.h"
#include "matplotlibcpp.h"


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
#include <limits>
#include <ctime>
#include <vector>

#define NSEC_PER_SEC 1000000000
#define VECTOR_LEN 13000

enum {
   cmd_switch_off=1,
   cmd_zero,
   cmd_encoder,
   cmd_ready_switch_on,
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
int is_killed= 0;//0-正常运行 1-设置零点  2-退出程序
static OSAL_THREAD_HANDLE thread2;

static bool homing_zero_sent = false;
static bool homing_range_valid = false;
static uint64_t homing_zero_hs = 0;
static double joint1_min = std::numeric_limits<double>::max();
static double joint1_max = -std::numeric_limits<double>::max();
static double joint2_min = std::numeric_limits<double>::max();
static double joint2_max = -std::numeric_limits<double>::max();

static void update_range(double q1, double q2)
{
    if (!homing_range_valid)
    {
        joint1_min = joint1_max = q1;
        joint2_min = joint2_max = q2;
        homing_range_valid = true;
        return;
    }

    joint1_min = std::min(joint1_min, q1);
    joint1_max = std::max(joint1_max, q1);
    joint2_min = std::min(joint2_min, q2);
    joint2_max = std::max(joint2_max, q2);
}

static void write_homing_state()
{
    if (!homing_zero_sent || !homing_range_valid)
    {
        printf("homing state not written: zero/range is incomplete.\n");
        return;
    }

    std::vector<std::string> roots = {"../../..", "..", "."};
    std::string path;
    for (const auto& root : roots)
    {
        std::string homing_cmake = root + "/homing/CMakeLists.txt";
        std::string dynamics_cmake = root + "/dynamics_calibration/CMakeLists.txt";
        if (access(homing_cmake.c_str(), F_OK) == 0 &&
            access(dynamics_cmake.c_str(), F_OK) == 0)
        {
            path = root + "/homing_state.cfg";
            break;
        }
    }

    if (path.empty())
    {
        path = "homing_state.cfg";
    }

    std::ofstream state_file(path);
    if (!state_file.is_open())
    {
        printf("failed to write homing state file.\n");
        return;
    }

    state_file << "valid=1\n";
    state_file << "created_unix=" << static_cast<long long>(time(NULL)) << "\n";
    state_file << "joint1_min=" << joint1_min << "\n";
    state_file << "joint1_max=" << joint1_max << "\n";
    state_file << "joint2_min=" << joint2_min << "\n";
    state_file << "joint2_max=" << joint2_max << "\n";
    state_file.close();
    printf("homing state written to %s\n", path.c_str());
    printf("joint1 range: [%.3f, %.3f], joint2 range: [%.3f, %.3f]\n",
           joint1_min, joint1_max, joint2_min, joint2_max);
}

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

    MiniBoard* test_motor = dynamic_cast<MiniBoard*>(slave_dict[0].get());
    
    control_word_mux.lock();
    control_word = cmd_switch_off;
    control_word_mux.unlock();

    struct timespec ts, tnow, start;
    int64_t cycletime = 1000 * 1000;//ns
    int64_t toff = 0, diff, avg = 0, maxt = 0;//ns
    double log_time; 

    uint8_t data_buffer[8];

    //从电机轴正对电机取正方向，力矩正方向和速度正方向相同，但是反馈帧的力矩=-1 * 实际力矩(厂家的bug)

    clock_gettime(CLOCK_MONOTONIC, &start);
    clock_gettime(CLOCK_MONOTONIC, &ts);//系统启动至今的时间
    while (is_killed != 2)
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

        /*test_motor control */
     // do_motor_pack_msg(data_buffer, q_des, dq_des, kp_p_des, kd_p_des, kp_v_des, kd_v_des, ki_v_des,     0, motor_no);//servo
     // do_motor_pack_msg(data_buffer, q_des, dq_des, kp_p_des, kd_p_des,        0,        0,        0, t_des, motor_no);//torque_position_mix
     // do_motor_pack_msg(data_buffer,     0, dq_des,        0,        0, kp_v_des,        0, ki_v_des,     0, motor_no);//velocity

        
        test_motor->leg_cmd_.hs = hs;
        // test_motor->leg_cmd_.motor_1 = byte_8.udata;
        // printf("motor_1=%llx\n",byte_8.udata);
        // printf("motor_1=%lu\n",byte_8.udata);

        control_word_mux.lock();
        bool sent_zero_this_cycle = false;
        if(control_word == cmd_ready_switch_on)
        {
            control_word = cmd_zero;
            sent_zero_this_cycle = true;
        }
        else if(control_word == cmd_zero)
        {
            control_word = cmd_switch_off;
        }
        else 
        {
            control_word = cmd_switch_off;
        }

        control_word_mux.unlock();

        test_motor->leg_cmd_.control_word = control_word;

        rt_ethercat_set_command();
        rt_ethercat_run();//检查是否丢包
        rt_ethercat_get_data();

        MotorStatus motor1_status{}, motor2_status{};
        byte_8.udata = test_motor->leg_data_.motor_1;
        motor_unpack_msg(byte_8.buffer, 1, motor1_status);
        byte_8.udata = test_motor->leg_data_.motor_2;
        motor_unpack_msg(byte_8.buffer, 2, motor2_status);

        if (sent_zero_this_cycle)
        {
            homing_zero_sent = true;
            homing_zero_hs = hs;
            homing_range_valid = false;
            printf("zero command sent, start moving joints to record safe range.\n");
        }

        if (homing_zero_sent && hs > homing_zero_hs + 200)
        {
            update_range(motor1_status.position, motor2_status.position);
        }

        if(hs%500==0) //200ms
        {
            printf("joint 1:%.3f [rad]\n",motor1_status.position);
            printf("joint 2:%.3f [rad]\n",motor2_status.position);
            if (homing_range_valid)
            {
                printf("range 1:[%.3f, %.3f], range 2:[%.3f, %.3f]\n",
                       joint1_min, joint1_max, joint2_min, joint2_max);
            }
        }
    }
}

void signal_callback(int sig)
{
    if(is_killed == 0)
    {
        is_killed = 1;
        control_word = cmd_ready_switch_on;
        printf("homing...\n");
    }
    else if(is_killed == 1)
    {
        is_killed = 2;
        printf("program stop!\n");
    }
}


int main() {
    
    init_motor_config();
    rt_ethercat_config();

    std::string if_name("eno1");
    rt_ethercat_init(if_name);

    osal_thread_create((void*)&thread2, 128000, (void*)&run_main, NULL);
    // osal_thread_create((void*)&thread3, stack64k*4, (void*)&scanKeyboard, NULL);  
    //run_main();
    signal(SIGINT, signal_callback);
    while(true) {
            if(is_killed ==0||is_killed == 1)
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
    write_homing_state();
    ec_close();
    return 0;
}

