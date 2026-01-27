/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
/**************************************************************************************************************
*程序功能：PROPELLRE控制报文的处理文件
*函数功能：解析报文相关数据变量和应用
****************************************************************************************************************/

#include <AP_HAL/AP_HAL.h>

#if HAL_MAX_CAN_PROTOCOL_DRIVERS

#include <AP_HAL/utility/sparse-endian.h>
#include <AP_BoardConfig/AP_BoardConfig.h>
#include <AP_CANManager/AP_CANManager.h>
#include <AP_Common/AP_Common.h>
#include <AP_Scheduler/AP_Scheduler.h>
#include <SRV_Channel/SRV_Channel.h>
#include <GCS_MAVLink/GCS.h>
#include "AP_PropellerCAN.h"
#include <AP_Logger/AP_Logger.h>
#include <stdio.h>
#include <AP_GPS/AP_GPS.h>


extern const AP_HAL::HAL& hal;

#if HAL_CANMANAGER_ENABLED
#define debug_can(level_debug, fmt, args...) do { AP::can().log_text(level_debug, "PropellerCAN",  fmt, ##args); } while (0)
#else
#define debug_can(level_debug, fmt, args...)
#endif
#define BYTE 8
// stupid compiler is not able to optimise this under gnu++11
// move this back when moving to gnu++17
//*********************** 设置报文的发送速率，这里用的是us注意转换，设置的时间注意数值范围***********************//
const uint16_t AP_PropellerCAN::PropellerCAN_SEND_TIMEOUT_US = 500;
const AP_Param::GroupInfo AP_PropellerCAN::var_info[] = {

    AP_GROUPINFO("1_FOR", 1, AP_PropellerCAN, _motor_reverse[0], 1),

    // @Param: 2_FOR
    // @DisplayName: Motor normal or reverse
    // @Description: Used to change motor rotation FORs without changing wires
    // @Values: 1:normal,-1:reverse
    // @User: Standard
    AP_GROUPINFO("2_FOR", 2, AP_PropellerCAN, _motor_reverse[1], 1),

    // @Param: 3_FOR
    // @DisplayName: Motor normal or reverse
    // @Description: Used to change motor rotation FORs without changing wires
    // @Values: 1:normal,-1:reverse
    // @User: Standard
    AP_GROUPINFO("3_FOR", 3, AP_PropellerCAN, _motor_reverse[2], 1),

    // @Param: 4_FOR
    // @DisplayName: Motor normal or reverse
    // @Description: Used to change motor rotation FORs without changing wires
    // @Values: 1:normal,-1:reverse
    // @User: Standard
    AP_GROUPINFO("4_FOR", 4, AP_PropellerCAN, _motor_reverse[3], 1),

    // @Param: 5_FOR
    // @DisplayName: Motor normal or reverse
    // @Description: Used to change motor rotation FORs without changing wires
    // @Values: 1:normal,-1:reverse
    // @User: Standard
    AP_GROUPINFO("5_FOR", 5, AP_PropellerCAN, _motor_reverse[4], 1),

    // @Param: 6_FOR
    // @DisplayName: Motor normal or reverse
    // @Description: Used to change motor rotation FORs without changing wires
    // @Values: 1:normal,-1:reverse
    // @User: Standard
    AP_GROUPINFO("6_FOR", 6, AP_PropellerCAN, _motor_reverse[5], 1),

    // @Param: 7_FOR
    // @DisplayName: Motor normal or reverse
    // @Description: Used to change motor rotation FORs without changing wires
    // @Values: 1:normal,-1:reverse
    // @User: Standard
    AP_GROUPINFO("7_FOR", 7, AP_PropellerCAN, _motor_reverse[6], 1),

    // @Param: 8_FOR
    // @DisplayName: Motor normal or reverse
    // @Description: Used to change motor rotation FORs without changing wires
    // @Values: 1:normal,-1:reverse
    // @User: Standard
    AP_GROUPINFO("8_FOR", 8, AP_PropellerCAN, _motor_reverse[7], 1),
     // @Param: 8_FOR
    // @DisplayName: Motor normal or reverse
    // @Description: Used to change motor rotation FORs without changing wires
    // @Values: 1:normal,-1:reverse
    // @User: Standard
     AP_GROUPINFO("9_FOR", 9, AP_PropellerCAN, _motor_reverse[8], 1),

    // @Param: 10_FOR
    // @DisplayName: Motor normal or reverse
    // @Description: Used to change motor rotation FORs without changing wires
    // @Values: 1:normal,-1:reverse
    // @User: Standard
    AP_GROUPINFO("10_FOR", 10, AP_PropellerCAN, _motor_reverse[9], 1),

    // @Param: 11_FOR
    // @DisplayName: Motor normal or reverse
    // @Description: Used to change motor rotation FORs without changing wires
    // @Values: 1:normal,-1:reverse
    // @User: Standard
    AP_GROUPINFO("11_FOR", 11, AP_PropellerCAN, _motor_reverse[10], 1),

    // @Param: 12_FOR
    // @DisplayName: Motor normal or reverse
    // @Description: Used to change motor rotation FORs without changing wires
    // @Values: 1:normal,-1:reverse
    // @User: Standard
    AP_GROUPINFO("12_FOR", 12, AP_PropellerCAN, _motor_reverse[11], 1),
     // @Param: 12_FOR
    // @DisplayName: Motor normal or reverse
    // @Description: Used to change motor rotation FORs without changing wires
    // @Values: 1:normal,-1:reverse
    // @User: Standard
    AP_GROUPINFO("13_FOR", 13, AP_PropellerCAN, _motor_reverse[12], 1),
     // @Param: 12_FOR
    // @DisplayName: Motor normal or reverse
    // @Description: Used to change motor rotation FORs without changing wires
    // @Values: 1:normal,-1:reverse
    // @User: Standard
    AP_GROUPINFO("14_FOR", 14, AP_PropellerCAN, _motor_reverse[13], 1),
     // @Param: 12_FOR
    // @DisplayName: Motor normal or reverse
    // @Description: Used to change motor rotation FORs without changing wires
    // @Values: 1:normal,-1:reverse
    // @User: Standard
    AP_GROUPINFO("15_FOR", 15, AP_PropellerCAN, _motor_reverse[14], 1),
     // @Param: 12_FOR
    // @DisplayName: Motor normal or reverse
    // @Description: Used to change motor rotation FORs without changing wires
    // @Values: 1:normal,-1:reverse
    // @User: Standard
    AP_GROUPINFO("16_FOR", 16, AP_PropellerCAN, _motor_reverse[15], 1),


    AP_GROUPEND
};
//*********************** 功能函数***********************//
AP_PropellerCAN::AP_PropellerCAN()
{
    debug_can(AP_CANManager::LOG_INFO, "PropellerCAN: constructed\n\r");
    //  (void)COMMAND_STOP;
    //  (void)MOTOR_DATA5;
}
//*********************** 判断是否选择PROPELLRE报文驱动***********************//
AP_PropellerCAN *AP_PropellerCAN::get_pcan(uint8_t driver_index)
{
    if (driver_index >= AP::can().get_num_drivers() ||
        AP::can().get_driver_type(driver_index) != AP_CAN::Protocol::PropellerCAN) {
        return nullptr;
    }
    return static_cast<AP_PropellerCAN*>(AP::can().get_driver(driver_index));
}

//*********************** 判断是否接收PROPELLRE报文***********************//
bool AP_PropellerCAN::add_interface(AP_HAL::CANIface* can_iface)
{
    if (_can_iface != nullptr) {
        debug_can(AP_CANManager::LOG_ERROR, "PropellerCAN: Multiple Interface not supported\n\r");
        return false;
    }

    _can_iface = can_iface;

    if (_can_iface == nullptr) {
        debug_can(AP_CANManager::LOG_ERROR, "PropellerCAN: CAN driver not found\n\r");
        return false;
    }

    if (!_can_iface->is_initialized()) {
        debug_can(AP_CANManager::LOG_ERROR, "PropellerCAN: Driver not initialized\n\r");
        return false;
    }

    if (!_can_iface->set_event_handle(&sem_handle)) {
        debug_can(AP_CANManager::LOG_ERROR, "PropellerCAN: Cannot add event handle\n\r");
        return false;
    }
    return true;
}


//*********************** 初始化CAN报文***********************//
void AP_PropellerCAN::init(uint8_t driver_index, bool enable_filters)
{
    _driver_index = driver_index;

    debug_can(AP_CANManager::LOG_DEBUG, "PropellerCAN: starting init\n\r");

    if (_initialized) {
        debug_can(AP_CANManager::LOG_ERROR, "PropellerCAN: already initialized\n\r");
        return;
    }

    if (_can_iface == nullptr) {
        debug_can(AP_CANManager::LOG_ERROR, "PropellerCAN: Interface not found\n\r");
        return;
    }

    // start calls to loop in separate thread
    if (!hal.scheduler->thread_create(FUNCTOR_BIND_MEMBER(&AP_PropellerCAN::loop, void), _thread_name, 4096, AP_HAL::Scheduler::PRIORITY_MAIN, 1)) {
        debug_can(AP_CANManager::LOG_ERROR, "PropellerCAN: couldn't create thread\n\r");
        return;
    }

    _initialized = true;

    debug_can(AP_CANManager::LOG_DEBUG, "PropellerCAN: init done\n\r");

    return;
}

//*********************** 函数运行主历程***********************//
void AP_PropellerCAN::loop()
{
   
    uint16_t esc_tx_counter = 0;
    while (true) {
        if (!_initialized) {
            
            debug_can(AP_CANManager::LOG_DEBUG, "PropellerCAN: not initialized\n\r");
            hal.scheduler->delay_microseconds(2000);
            continue;
        }
       
        // check for updates
        if (update_count == update_count_sent) {
            hal.scheduler->delay_microseconds(1000);
            continue;
        }
        _esc_hz=constrain_int16(50, 1, 500);
        uint16_t escCmdRateMs =1000 / _esc_hz;
        uint64_t timeout = AP_HAL::micros64() + 250ULL;
        hal.scheduler->delay_microseconds(1000);
         if (esc_tx_counter++ > escCmdRateMs) {
            esc_tx_counter = 0;
            send_CMA_messages();
            send_CMB_messages();
            send_CMC_messages();
            send_CMD_messages();
        }
        
            AP_HAL::CANFrame recv_frame;
            while (read_frame(recv_frame, timeout)) {
                if (recv_frame.id ==(PROPELLRE_CM1_RESERVE| AP_HAL::CANFrame::FlagEFF)) {
                    PROPELLRE_CM1_RESERVE_t cm1_data;
                    memcpy(cm1_data.data,recv_frame.data,sizeof(cm1_data.data));
                    PROPELLRE_CM1_RESERVE_1.speed=cm1_data.speed;
                    PROPELLRE_CM1_RESERVE_1.Torque_curr=cm1_data.Torque_curr;
                    PROPELLRE_CM1_RESERVE_1.temp=cm1_data.temp;
                    PROPELLRE_CM1_RESERVE_1.status=cm1_data.status;
                    PROPELLRE_CM1_RESERVE_1.falut=cm1_data. falut;
                    
                } 
            }
    }

}

//*********************** 写入报文***********************//
bool AP_PropellerCAN::write_frame(AP_HAL::CANFrame &out_frame, uint64_t timeout)
{
    // wait for space in buffer to send command

    bool read_select = false;
    bool write_select = true;
    bool ret;
    do {
        ret = _can_iface->select(read_select, write_select, &out_frame, timeout);
        if (!ret || !write_select) {
            // delay if no space is available to send
            hal.scheduler->delay_microseconds(100);
        }
    } while (!ret || !write_select);

    // send frame and return success
    return (_can_iface->send(out_frame, timeout, AP_HAL::CANIface::AbortOnError) == 1);
}

//*********************** 读取报文***********************//
bool AP_PropellerCAN::read_frame(AP_HAL::CANFrame &recv_frame, uint64_t timeout)
{
    // wait for space in buffer to read
    bool read_select = true;
    bool write_select = false;
    int ret = _can_iface->select(read_select, write_select, nullptr, timeout);
    if (!ret || !read_select) {
        // return false if no data is available to read
        return false;
    }
    uint64_t time;
    AP_HAL::CANIface::CanIOFlags flags {};

    // read frame and return success
    return (_can_iface->receive(recv_frame, time, flags) == 1);
}
//***********************更新遥控，软件的控制值将对应参数反馈给报文***********************//
void AP_PropellerCAN::update()
{
    // take semaphore and update outputs
    {
        //WITH_SEMAPHORE(_output.sem);
        // const bool armed = hal.util->get_soft_armed();
        for (uint8_t i = 0; i < MIN(PropellerCAN_MAX_NUM_ESCS, 16); i++) {
            const SRV_Channel *c = SRV_Channels::srv_channel(i);
            //if (!armed || (c == nullptr))
            if (c == nullptr) {
                _scaled_output[i] = 0;
            } else {
                const uint16_t pwm_out = c->get_output_pwm();
                _scaled_output[i] = pwm_out;
            }
        }
       update_count++;  
    }

}
void AP_PropellerCAN::send_CMA_messages()
{
    AP_HAL::CANFrame txFrame {};
    uint64_t timeout = AP_HAL::micros64() + 1000ULL;
    PROPELLRE_cm_send1_cmd_t CMD_sent_cmd;
    memset(&CMD_sent_cmd, 0, sizeof(PROPELLRE_cm_send1_cmd_t));
    WITH_SEMAPHORE(_telem_sem);
   CMD_sent_cmd.motor1 =  motor_speed(_scaled_output[0],_motor_reverse[0]) ;//PROPELLRE_CM_speed[0];
   CMD_sent_cmd.motor2 =  0;//PROPELLRE_CM_fower[0];
   CMD_sent_cmd.motor3 = 0;
   CMD_sent_cmd.motor4 =  motor_speed(_scaled_output[1],_motor_reverse[1]) ;//PROPELLRE_CM_speed[1]; 
   CMD_sent_cmd.motor5 =  _motor_reverse[1];//PROPELLRE_CM_fower[1];
   CMD_sent_cmd.motor6 = 0;
   CMD_sent_cmd.motor7 = motor_speed(_scaled_output[2],_motor_reverse[2]) ;//PROPELLRE_CM_speed[2];
   CMD_sent_cmd.motor8 =  _motor_reverse[2];//PROPELLRE_CM_fower[2];
   CMD_sent_cmd.motor9 =0;
   CMD_sent_cmd.motor10 =  motor_speed(_scaled_output[3],_motor_reverse[3]) ;//PROPELLRE_CM_speed[3];
   CMD_sent_cmd.motor11 =  _motor_reverse[3];//PROPELLRE_CM_fower[3];
   CMD_sent_cmd.motor12 = 0;  // 第1字节 = 08
txFrame = {((uint16_t)PROPELLRE_CM_SEND1 & AP_HAL::CANFrame::MaskStdID), CMD_sent_cmd.data, sizeof(CMD_sent_cmd.data)};
write_frame(txFrame , timeout);
}
void AP_PropellerCAN::send_CMB_messages()
{
    AP_HAL::CANFrame txFrame {};
    uint64_t timeout = AP_HAL::micros64() + 1000ULL;
    PROPELLRE_cm_send2_cmd_t CMD_sent_cmd1;
    memset(&CMD_sent_cmd1, 0, sizeof(PROPELLRE_cm_send2_cmd_t));
    WITH_SEMAPHORE(_telem_sem);
   CMD_sent_cmd1.motor1 =  motor_speed(_scaled_output[4],_motor_reverse[4]) ;//PROPELLRE_CM_speed[4];
   CMD_sent_cmd1.motor2 =  _motor_reverse[4];//PROPELLRE_CM_fower[4];
   CMD_sent_cmd1.motor3 = 0;
   CMD_sent_cmd1.motor4 = motor_speed(_scaled_output[5],_motor_reverse[5]) ;//PROPELLRE_CM_speed[5]; 
   CMD_sent_cmd1.motor5 =  _motor_reverse[5];//PROPELLRE_CM_fower[5];
   CMD_sent_cmd1.motor6 = 0;
   CMD_sent_cmd1.motor7 =  _scaled_output[6];//PROPELLRE_CM_speed[6];
   CMD_sent_cmd1.motor8 =  _motor_reverse[6];//PROPELLRE_CM_fower[6];
   CMD_sent_cmd1.motor9 =0;
   CMD_sent_cmd1.motor10 =  _scaled_output[7];//PROPELLRE_CM_speed[7];
   CMD_sent_cmd1.motor11 =  _motor_reverse[7];//PROPELLRE_CM_fower[7];
   CMD_sent_cmd1.motor12 = 0;
txFrame = {((uint16_t)PROPELLRE_CM_SEND2 & AP_HAL::CANFrame::MaskStdID), CMD_sent_cmd1.data, sizeof(CMD_sent_cmd1.data)};
write_frame(txFrame , timeout);
}
void AP_PropellerCAN::send_CMC_messages()
{
    AP_HAL::CANFrame txFrame {};
    uint64_t timeout = AP_HAL::micros64() + 1000ULL;
    PROPELLRE_cm_send3_cmd_t CMD_sent_cmd2;
    memset(&CMD_sent_cmd2, 0, sizeof(PROPELLRE_cm_send3_cmd_t));
    WITH_SEMAPHORE(_telem_sem);
       CMD_sent_cmd2.motor1 = _scaled_output[8];//PROPELLRE_CM_speed[8];
   CMD_sent_cmd2.motor2 =  _motor_reverse[8];//PROPELLRE_CM_fower[8];
   CMD_sent_cmd2.motor3 = 0;
   CMD_sent_cmd2.motor4 =   _scaled_output[9];//PROPELLRE_CM_speed[9]; 
   CMD_sent_cmd2.motor5 =  _motor_reverse[9];//PROPELLRE_CM_fower[9];
   CMD_sent_cmd2.motor6 = 0;
   CMD_sent_cmd2.motor7 =  _scaled_output[10];//PROPELLRE_CM_speed[10];
   CMD_sent_cmd2.motor8 =  _motor_reverse[10];//PROPELLRE_CM_fower[10];
   CMD_sent_cmd2.motor9 =0;
   CMD_sent_cmd2.motor10 =   _scaled_output[11];//PROPELLRE_CM_speed[11];
   CMD_sent_cmd2.motor11 =  _motor_reverse[11];//PROPELLRE_CM_fower[11];
   CMD_sent_cmd2.motor12 = 0;
txFrame = {((uint16_t)PROPELLRE_CM_SEND3 & AP_HAL::CANFrame::MaskStdID), CMD_sent_cmd2.data, sizeof(CMD_sent_cmd2.data)};
write_frame(txFrame , timeout);
}
void AP_PropellerCAN::send_CMD_messages()
{
    AP_HAL::CANFrame txFrame {};
    uint64_t timeout = AP_HAL::micros64() + 1000ULL;
    PROPELLRE_cm_send4_cmd_t CMD_sent_cmd3;
    memset(&CMD_sent_cmd3, 0, sizeof(PROPELLRE_cm_send4_cmd_t));
    WITH_SEMAPHORE(_telem_sem);
   CMD_sent_cmd3.motor1 =  _scaled_output[12];//PROPELLRE_CM_speed[12];
   CMD_sent_cmd3.motor2 = _motor_reverse[12];//PROPELLRE_CM_fower[12];
   CMD_sent_cmd3.motor3 = 0;
   CMD_sent_cmd3.motor4 =  _scaled_output[13];//PROPELLRE_CM_speed[13]; 
   CMD_sent_cmd3.motor5 =  _motor_reverse[13];//PROPELLRE_CM_fower[13];
   CMD_sent_cmd3.motor6 = 0;
   CMD_sent_cmd3.motor7 =  _scaled_output[14];//PROPELLRE_CM_speed[14];
   CMD_sent_cmd3.motor8 =  _motor_reverse[14];//PROPELLRE_CM_fower[14];
   CMD_sent_cmd3.motor9 =0;
   CMD_sent_cmd3.motor10 = _scaled_output[15];//PROPELLRE_CM_speed[15];
   CMD_sent_cmd3.motor11 = _motor_reverse[15];// PROPELLRE_CM_fower[15];
   CMD_sent_cmd3.motor12 =0;
txFrame = {((uint16_t)PROPELLRE_CM_SEND4 & AP_HAL::CANFrame::MaskStdID), CMD_sent_cmd3.data, sizeof(CMD_sent_cmd3.data)};
write_frame(txFrame , timeout);
}
uint16_t AP_PropellerCAN:: motor_speed(double pwm,int forward)
{
   uint16_t speed;
    if (pwm> 1491 && pwm < 1510)
    {
        speed=1000;
        return speed;
    }
   else if (pwm <= 1491 && pwm >= 1100&&!forward) {
     
       speed=(uint16_t)MAX(((1000-2000)*(pwm - 1051)/(1490 - 1051) + 2000),0);
       return speed;
    } else if (pwm <= 1900 && pwm >= 1510&&forward) {
         speed= (uint16_t)MAX(((2000-1000)*(pwm - 1520)/(1900 - 1510) + 1000),0);
        return speed;
   }
    return 0;
}
#endif // HAL_NUM_CAN_IFACES
