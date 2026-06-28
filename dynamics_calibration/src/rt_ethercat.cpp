//
// Created by han on 2021/6/15.
//

#include "rt_ethercat.h"

#include "ethercat.h"
#include <mutex>



std::unordered_map<int, std::shared_ptr<EthercatSlaveBase>> slave_dict;


#define EC_TIMEOUTMON 500

static char IOmap[4096];
static int expectedWKC;
static boolean needlf;
static boolean inOP;
static volatile int wkc;
static OSAL_THREAD_HANDLE thread1;
static uint8 currentgroup = 0;

//#define ADAPTER_NAME "eno1"

static void degraded_handler() {
    //shut of gpio enables
    // estop();
    printf("[EtherCAT Error] Logging error...\n");
    time_t current_time = time(NULL);
    char* time_str = ctime(&current_time);
    printf("ESTOP. EtherCAT became degraded at %s.\n", time_str);
    printf("[EtherCAT Error] Stopping RT process.\n");
    exit(0);
}

static int slave_dc_config(uint16 slave)
{
//  ec_dcsync0(slave,   active,           cycletime,  calc and copy time)
    ec_dcsync0(slave,   true,    5000000U,   1000U);
    printf("ec_dcsync0 called on slave %u\n",slave);
    return 0;
}

static int drive_write_u8(uint16 slave, uint16 index, uint8 subindex, uint8 value)
{
   int wkc;

   wkc = ec_SDOwrite(slave, index, subindex, FALSE, sizeof(value), &value, EC_TIMEOUTRXM);

   return wkc;
}
// static int drive_writeu_s8(uint16 slave, uint16 index, uint8 subindex, int8 value)
// {
//    int wkc;

//    wkc = ec_SDOwrite(slave, index, subindex, FALSE, sizeof(value), &value, EC_TIMEOUTRXM);

//    return wkc;
// }
static int drive_write_u16(uint16 slave, uint16 index, uint8 subindex, uint16 value)
{
   int wkc;

   wkc = ec_SDOwrite(slave, index, subindex, FALSE, sizeof(value), &value, EC_TIMEOUTRXM);

   return wkc;
}
// static int drive_write_s16(uint16 slave, uint16 index, uint8 subindex, int16 value)
// {
//    int wkc;

//    wkc = ec_SDOwrite(slave, index, subindex, FALSE, sizeof(value), &value, EC_TIMEOUTRXM);

//    return wkc;
// }
static int drive_write_u32(uint16 slave, uint16 index, uint8 subindex, uint32 value)
{
   int wkc;

   wkc = ec_SDOwrite(slave, index, subindex, FALSE, sizeof(value), &value, EC_TIMEOUTRXM);

   return wkc;
}
// static int drive_write_s32(uint16 slave, uint16 index, uint8 subindex, int32 value)
// {
//    int wkc;

//    wkc = ec_SDOwrite(slave, index, subindex, FALSE, sizeof(value), &value, EC_TIMEOUTRXM);

//    return wkc;
// }
int EK3002_setup(uint16 slave)
{
   int wkc = 0;

   printf("EK3002 setup\n");

   wkc += drive_write_u8(slave, 0x1C13, 0, 0);//inputs

   wkc += drive_write_u16(slave, 0x1C13, 1, 0x1A01);//channel 1
   wkc += drive_write_u16(slave, 0x1C13, 2, 0x1A03);//channel 2

   wkc += drive_write_u8(slave, 0x1C13, 0, 2);

   strncpy(ec_slave[slave].name, "EK3002", EC_MAXNAME);

   if (wkc != 4) // read or write = 1, read and write = 3
   {
      printf("EK3002 setup failed\nwkc: %d\n", wkc);
      return -1;
   }
   else
      printf("EK3002 setup succeed.\n");
   return 0;
}
int ElmoDrive_setup(uint16 slave)
{
   int wkc = 0;

   printf("ElmoDrive setup\n");

   wkc += drive_write_u8(slave, 0x1C12, 0, 0);//outputs
   wkc += drive_write_u8(slave, 0x1C13, 0, 0);//inputs

   wkc += drive_write_u8(slave, 0x1A07, 0, 0);//TPDO
   wkc += drive_write_u32(slave, 0x1A07, 1, 0x60410010); // Statusword
   wkc += drive_write_u32(slave, 0x1A07, 2, 0x60610008); // modes of operation
   wkc += drive_write_u32(slave, 0x1A07, 3, 0x60770010); // torque actual value
   wkc += drive_write_u32(slave, 0x1A07, 4, 0x606c0020); //  velocity actual value
   wkc += drive_write_u8(slave, 0x1A07, 0, 4);

   wkc += drive_write_u8(slave, 0x1607, 0, 0);//RPDO
   wkc += drive_write_u32(slave, 0x1607, 1, 0x60400010); // contorl word
   wkc += drive_write_u32(slave, 0x1607, 2, 0x60600008); // modes of operation
   wkc += drive_write_u32(slave, 0x1607, 3, 0x60ff0020); // Target velocity
   wkc += drive_write_u8(slave, 0x1607, 0, 3);

   wkc += drive_write_u16(slave, 0x1C12, 1, 0x1607);
   wkc += drive_write_u8(slave, 0x1C12, 0, 1);

   wkc += drive_write_u16(slave, 0x1C13, 1, 0x1A07);
   wkc += drive_write_u8(slave, 0x1C13, 0, 1);

   strncpy(ec_slave[slave].name, "Drive", EC_MAXNAME);

   if (wkc != 17) // read or write = 1, read and write = 3
   {
      printf("ElmoDrive setup failed\nwkc: %d\n", wkc);
      return -1;
   }
   else
      printf("ElmoDrive setup succeed.\n");

   return 0;
}

static int run_ethercat(const char *ifname) {
    int i, oloop, iloop, chk;
    needlf = FALSE;
    inOP = FALSE;


    /* initialise SOEM, bind socket to ifname */
    if (ec_init(ifname))
    {
        printf("[EtherCAT Init] Initialization on device %s succeeded.\n",ifname);
        /* find and auto-config slaves */

        if ( ec_config_init(FALSE) > 0 )
        {
            printf("[EtherCAT Init] %d slaves found and configured.\n",ec_slavecount);
            if(ec_slavecount < 1)
            {
                printf("[RT EtherCAT] Warning: Expected %d legs, found %d.\n", 1, ec_slavecount);
            }

            /*if ((ec_slavecount >= 1)) {
                for (int cnt = 1; cnt <= ec_slavecount; cnt++) {
                    printf("Found %s at position %d\n", ec_slave[cnt].name, cnt);
                    ec_slave[cnt].PO2SOconfig = &slave_dc_config;
                }
            }*/
            ec_slave[2].PO2SOconfig = EK3002_setup;
            ec_slave[3].PO2SOconfig = ElmoDrive_setup;
            ec_config_map(&IOmap);
            ec_configdc();

            printf("[EtherCAT Init] Mapped slaves.\n");
            /* wait for all slaves to reach SAFE_OP state */
            ec_statecheck(0, EC_STATE_SAFE_OP,  EC_TIMEOUTSTATE * 4);

            for(int slave_idx = 1; slave_idx <= ec_slavecount; slave_idx++) {
                printf("[SLAVE %d]\n", slave_idx);
                printf("  IN  %d bytes, %d bits\n", ec_slave[slave_idx].Ibytes, ec_slave[slave_idx].Ibits);
                printf("  OUT %d bytes, %d bits\n", ec_slave[slave_idx].Obytes, ec_slave[slave_idx].Obits);
                printf("  %s \n", ec_slave[slave_idx].name);
                printf("\n");
            }

            oloop = ec_slave[0].Obytes;
            if ((oloop == 0) && (ec_slave[0].Obits > 0)) oloop = 1;
            if (oloop > 8) oloop = 8;
            iloop = ec_slave[0].Ibytes;
            if ((iloop == 0) && (ec_slave[0].Ibits > 0)) iloop = 1;
            if (iloop > 8) iloop = 8;

            printf("[EtherCAT Init] segments : %d : %d %d %d %d\n",ec_group[0].nsegments ,ec_group[0].IOsegment[0],ec_group[0].IOsegment[1],ec_group[0].IOsegment[2],ec_group[0].IOsegment[3]);

            printf("[EtherCAT Init] Requesting operational state for all slaves...\n");
            expectedWKC = (ec_group[0].outputsWKC * 2) + ec_group[0].inputsWKC;
            printf("[EtherCAT Init] Calculated workcounter %d\n", expectedWKC);
            ec_slave[0].state = EC_STATE_OPERATIONAL;
            /* send one valid process data to make outputs in slaves happy*/
            ec_send_processdata();
            ec_receive_processdata(EC_TIMEOUTRET);
            /* request OP state for all slaves */
            ec_writestate(0);
            chk = 40;
            /* wait for all slaves to reach OP state */
            do
            {
                ec_send_processdata();
                ec_receive_processdata(EC_TIMEOUTRET);
                ec_statecheck(0, EC_STATE_OPERATIONAL, 50000);
            }
            while (chk-- && (ec_slave[0].state != EC_STATE_OPERATIONAL));

            if (ec_slave[0].state == EC_STATE_OPERATIONAL )
            {
                printf("[EtherCAT Init] Operational state reached for all slaves.\n");
                inOP = TRUE;
                return 1;

            }
            else
            {
                printf("[EtherCAT Error] Not all slaves reached operational state.\n");
                ec_readstate();

                for(i = 1; i<=ec_slavecount ; i++)
                {
                    if(ec_slave[i].state != EC_STATE_OPERATIONAL)
                    {

                        printf("[EtherCAT Error] Slave %d State=0x%2.2x StatusCode=0x%4.4x : %s\n",
                               i, ec_slave[i].state, ec_slave[i].ALstatuscode, ec_ALstatuscode2string(ec_slave[i].ALstatuscode));
                    }
                }
            }
        }
        else
        {
            printf("[EtherCAT Error] No slaves found!\n");
        }
    }
    else
    {
        printf("[EtherCAT Error] No socket connection on %s - are you running run.sh?\n",ifname);
    }
    return 0;
}

static int err_count = 0;
static int err_iteration_count = 0;
/**@brief EtherCAT errors are measured over this period of loop iterations */
#define K_ETHERCAT_ERR_PERIOD 100

/**@brief Maximum number of etherCAT errors before a fault per period of loop iterations */
#define K_ETHERCAT_ERR_MAX 20

static OSAL_THREAD_FUNC ecatcheck( void *ptr )
{
    (void)ptr;
    int slave = 0;
    while(1)
    {
        //count errors
        if(err_iteration_count > K_ETHERCAT_ERR_PERIOD)
        {
            err_iteration_count = 0;
            err_count = 0;
        }

        if(err_count > K_ETHERCAT_ERR_MAX)
        {
            //possibly shut down
            printf("[EtherCAT Error] EtherCAT connection degraded.\n");
            printf("[Simulink-Linux] Shutting down....\n");
            degraded_handler();
            break;
        }
        err_iteration_count++;

        if( inOP && ((wkc < expectedWKC) || ec_group[currentgroup].docheckstate))
        {
            if (needlf)
            {
                needlf = FALSE;
                printf("\n");
            }
            /* one ore more slaves are not responding */
            ec_group[currentgroup].docheckstate = FALSE;
            ec_readstate();
            for (slave = 1; slave <= ec_slavecount; slave++)
            {
                if ((ec_slave[slave].group == currentgroup) && (ec_slave[slave].state != EC_STATE_OPERATIONAL))
                {
                    ec_group[currentgroup].docheckstate = TRUE;
                    if (ec_slave[slave].state == (EC_STATE_SAFE_OP + EC_STATE_ERROR))
                    {
                        printf("[EtherCAT Error] Slave %d is in SAFE_OP + ERROR, attempting ack.\n", slave);
                        ec_slave[slave].state = (EC_STATE_SAFE_OP + EC_STATE_ACK);
                        ec_writestate(slave);
                        err_count++;
                    }
                    else if(ec_slave[slave].state == EC_STATE_SAFE_OP)
                    {
                        printf("[EtherCAT Error] Slave %d is in SAFE_OP, change to OPERATIONAL.\n", slave);
                        ec_slave[slave].state = EC_STATE_OPERATIONAL;
                        ec_writestate(slave);
                        err_count++;
                    }
                    else if(ec_slave[slave].state > 0)
                    {
                        if (ec_reconfig_slave(slave, EC_TIMEOUTMON))
                        {
                            ec_slave[slave].islost = FALSE;
                            printf("[EtherCAT Status] Slave %d reconfigured\n",slave);
                        }
                    }
                    else if(!ec_slave[slave].islost)
                    {
                        /* re-check state */
                        ec_statecheck(slave, EC_STATE_OPERATIONAL, EC_TIMEOUTRET);
                        if (!ec_slave[slave].state)
                        {
                            ec_slave[slave].islost = TRUE;
                            printf("[EtherCAT Error] Slave %d lost\n",slave);
                            err_count++;
                        }
                    }
                }
                if (ec_slave[slave].islost)
                {
                    if(!ec_slave[slave].state)
                    {
                        if (ec_recover_slave(slave, EC_TIMEOUTMON))
                        {
                            ec_slave[slave].islost = FALSE;
                            printf("[EtherCAT Status] Slave %d recovered\n",slave);
                        }
                    }
                    else
                    {
                        ec_slave[slave].islost = FALSE;
                        printf("[EtherCAT Status] Slave %d found\n",slave);
                    }
                }
            }
            if(!ec_group[currentgroup].docheckstate)
                printf("[EtherCAT Status] All slaves resumed OPERATIONAL.\n");
        }
        osal_usleep(50000);
    }
}

void rt_ethercat_init(std::string if_name)
{

    printf("[EtherCAT] Initializing EtherCAT\n");
    //initialize monitoring thread
    osal_thread_create((void*)&thread1, 128000, (void*)&ecatcheck, (void*) &ctime);

    //try initialization until it succeeds
    int i;
    int rc;
    for(i = 1; i < 100; i++)
    {
        printf("[EtherCAT] Attempting to start EtherCAT, try %d of 100.\n", i);
        rc = run_ethercat(if_name.c_str()); // todo?
        if(rc) break;
        osal_usleep(1000000);
    }
    if(rc) printf("[EtherCAT] EtherCAT successfully initialized on attempt %d \n", i);
    else
    {
        printf("[EtherCAT Error] Failed to initialize EtherCAT after 100 tries. \n");
    }

}


static int wkc_err_count = 0;
static int wkc_err_iteration_count = 0;

static std::mutex command_mutex, data_mutex;

void rt_ethercat_run()
{
    //check connection
    if(wkc_err_iteration_count > K_ETHERCAT_ERR_PERIOD)
    {
        wkc_err_count = 0;
        wkc_err_iteration_count = 0;
    }
    if(wkc_err_count > K_ETHERCAT_ERR_MAX)
    {
        printf("[EtherCAT Error] Error count too high!\n");
        //program terminates in degraded handler.
        degraded_handler();
    }

    //send
    command_mutex.lock();
    ec_send_processdata();
    command_mutex.unlock();

    //receive
    data_mutex.lock();
    wkc = ec_receive_processdata(EC_TIMEOUTRET);
    data_mutex.unlock();

    //check for dropped packet
    if(wkc < expectedWKC)
    {
        printf("\x1b[31m[EtherCAT Error] Dropped packet (Bad WKC!)\x1b[0m\n");
        wkc_err_count++;
    }
    wkc_err_iteration_count++;
}

void rt_ethercat_get_data() {
    data_mutex.lock();
    for (int i = 0; i < slave_dict.size(); ++i) {
        slave_dict[i]->updateRead();
    }
    data_mutex.unlock();

}
void rt_ethercat_set_command() {
    command_mutex.lock();
    for (int i = 0; i < slave_dict.size(); ++i) {
        slave_dict[i]->updateWrite();
    }
    command_mutex.unlock();
}

void rt_ethercat_config()
{
    // std::string name_1("EK1100");
    // std::shared_ptr<EthercatSlaveBase> tmp_1 = std::make_shared<ElmoBoard>(name_1, 1);
    // slave_dict[0] = tmp_1;

    //EK1100->EK3002->ElmoDrive->Minidrive
    // std::string name_1("EK3002");
    // std::shared_ptr<EthercatSlaveBase> tmp_1 = std::make_shared<EK3002>(name_1, 2);
    // slave_dict[0] = tmp_1;
    
    // std::string name_2("motor1");
    // std::shared_ptr<EthercatSlaveBase> tmp_2 = std::make_shared<ElmoBoard>(name_2, 3);
    // slave_dict[1] = tmp_2;

    std::string name_1("drive1");
    std::shared_ptr<EthercatSlaveBase> tmp_1 = std::make_shared<MiniBoard>(name_1, 1);
    slave_dict[0] = tmp_1;

    // std::string name_2("motor2");
    // std::shared_ptr<EthercatSlaveBase> tmp_2 = std::make_shared<MiniBoard>(name_2, 2);
    // slave_dict[1] = tmp_2;

}
