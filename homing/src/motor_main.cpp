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

        /*test_motor control */
     // do_motor_pack_msg(data_buffer, q_des, dq_des, kp_p_des, kd_p_des, kp_v_des, kd_v_des, ki_v_des,     0, motor_no);//servo
     // do_motor_pack_msg(data_buffer, q_des, dq_des, kp_p_des, kd_p_des,        0,        0,        0, t_des, motor_no);//torque_position_mix
     // do_motor_pack_msg(data_buffer,     0, dq_des,        0,        0, kp_v_des,        0, ki_v_des,     0, motor_no);//velocity

        
        test_motor->leg_cmd_.hs = hs;
        // test_motor->leg_cmd_.motor_1 = byte_8.udata;
        // printf("motor_1=%llx\n",byte_8.udata);
        // printf("motor_1=%lu\n",byte_8.udata);

        control_word_mux.lock();
        if(control_word == cmd_ready_switch_on)
        {
            control_word = cmd_zero;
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

        // logging...
        // if(hs%1000==0)
        // {
        //     printf("time:%f\n",log_time);
        // }
        if(hs%500==0) //200ms
        {
                
            MotorStatus tmp_ms{};
            byte_8.udata = test_motor->leg_data_.motor_1;
            motor_unpack_msg(byte_8.buffer, 1, tmp_ms);
            printf("joint 1:%.3f [rad]\n",tmp_ms.position);
            // printf("%lu\n",byte_8.udata);
                
            byte_8.udata = test_motor->leg_data_.motor_2;
            motor_unpack_msg(byte_8.buffer, 2, tmp_ms);
            printf("joint 2:%.3f [rad]\n",tmp_ms.position);
            // printf("%lu\n",byte_8.udata);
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
    ec_close();
    return 0;
}

