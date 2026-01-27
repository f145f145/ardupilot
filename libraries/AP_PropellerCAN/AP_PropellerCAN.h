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
*程序功能：PROPELLRE控制报文的头文件
*函数功能：定义报文相关数据变量和函数功能
****************************************************************************************************************/

#pragma once

#include <AP_ESC_Telem/AP_ESC_Telem_Backend.h>
#include <AP_CANManager/AP_CANDriver.h>
#include <AP_HAL/Semaphores.h>
#include <AP_Param/AP_Param.h>
#include <AP_GPS/AP_GPS.h>
#include <AP_HAL/AP_HAL.h>

#define PropellerCAN_MAX_NUM_ESCS 16

class CANTester;

class AP_PropellerCAN : public AP_CANDriver, public AP_ESC_Telem_Backend
{
    friend class CANTester;
public:
    AP_PropellerCAN();
    ~AP_PropellerCAN();

    static const struct AP_Param::GroupInfo var_info[];


    //***********************功能函数***********************//
    /*确保线程的独立性 */
    AP_PropellerCAN(const AP_PropellerCAN &other) = delete;
    AP_PropellerCAN &operator=(const AP_PropellerCAN&) = delete;
    const AP_HAL::HAL& hal = AP_HAL::get_HAL();

    // 判断是否设置相关CAN的线程
    static AP_PropellerCAN *get_pcan(uint8_t driver_index);

    // 初始化CAN驱动
    void init(uint8_t driver_index, bool enable_filters) override;
    bool add_interface(AP_HAL::CANIface* can_iface) override;

    // 从SRV下载相应的功能
    void update();

  private:


     static const     uint16_t PropellerCAN_SEND_TIMEOUT_US;
    
  
    //**********************************************//

    static constexpr uint16_t PROPELLRE_CM_SEND1     = 0x200;     	
    static constexpr uint16_t PROPELLRE_CM_SEND2     = 0x201;      
    static constexpr uint16_t PROPELLRE_CM_SEND3     = 0x202;     
    static constexpr uint16_t PROPELLRE_CM_SEND4     = 0x203;    
    static constexpr uint16_t PROPELLRE_CM_SEND5     = 0x400;    



    //***********************反馈报文***********************//


    static constexpr uint32_t PROPELLRE_CM1_RESERVE                       = 0x300;    	 	  
    static constexpr uint32_t PROPELLRE_CM2_RESERVE                       = 0x301;     	
    static constexpr uint32_t PROPELLRE_CM3_RESERVE                       = 0x302;     	
    static constexpr uint32_t PROPELLRE_CM4_RESERVE                       = 0x303;     	
    static constexpr uint32_t PROPELLRE_CM5_RESERVE                       = 0x304;        
    static constexpr uint32_t PROPELLRE_CM6_RESERVE                       = 0x305;     	
    static constexpr uint32_t PROPELLRE_CM7_RESERVE                       = 0x306;     	
    static constexpr uint32_t PROPELLRE_CM8_RESERVE                       = 0x307;     	
    static constexpr uint32_t PROPELLRE_CM9_RESERVE                       = 0x308;     	
    static constexpr uint32_t PROPELLRE_CM10_RESERVE                      = 0x309;     	
    static constexpr uint32_t PROPELLRE_CM11_RESERVE                      = 0x30A;    		
    static constexpr uint32_t PROPELLRE_CM12_RESERVE                      = 0x30B;    		
    static constexpr uint32_t PROPELLRE_CM13_RESERVE                      = 0x30C;    		
    static constexpr uint32_t PROPELLRE_CM14_RESERVE                      = 0x30D;    		
    static constexpr uint32_t PROPELLRE_CM15_RESERVE                      = 0x30E;    		
    static constexpr uint32_t PROPELLRE_CM16_RESERVE                      = 0x30F;    		



       
    //***********************CAN底层逻辑函数***********************//
    // l相当于主函数，发送和接受报文都在这个函数里面处理
    void loop();

    // 写入CAN报文
    bool write_frame(AP_HAL::CANFrame &out_frame, uint64_t timeout);

    // 读取CAN报文
    bool read_frame(AP_HAL::CANFrame &recv_frame, uint64_t timeout);

    void send_CMA_messages();
    void send_CMB_messages();
    void send_CMC_messages();
    void send_CMD_messages();
    uint16_t  motor_speed(double pwm,int forward);
    //CAN相关参数设定（程序自带）
    bool _initialized;
    char _thread_name[9];
    uint8_t _driver_index;
    AP_HAL::CANIface* _can_iface;
    uint16_t  _esc_hz;
    HAL_Semaphore _telem_sem;
    HAL_BinarySemaphore sem_handle;
    AP_Int8  _motor_reverse[16];
    //HAL_BinarySemaphore sem_handle
    //HAL_EventHandle _event_handle;

    // PWM output
   // HAL_Semaphore _rc_out_sem;
    uint16_t _scaled_output[PropellerCAN_MAX_NUM_ESCS];
    uint16_t update_count;          // counter increments each time main thread updates outputs
    uint16_t update_count_buffered; // counter when outputs copied to buffer before before sending to ESCs
    uint16_t update_count_sent;     // counter of outputs successfully sent
    uint8_t  send_stage;             // stage of sending algorithm (each stage sends one frame to ESCs)

    uint32_t time_ms;
    bool output_error; // true
    uint16_t  PROPELLRE_CM_speed[PropellerCAN_MAX_NUM_ESCS];				
    uint8_t   PROPELLRE_CM_fower[PropellerCAN_MAX_NUM_ESCS];			


    //报文数据结构
    union PROPELLRE_cm_send1_cmd_t {
        struct PACKED {
            uint16_t  motor1:10;
            uint16_t  motor2:1;	
            uint16_t  motor3:5;	
            uint16_t  motor4:10;
            uint16_t  motor5:1;	
            uint16_t  motor6:5;
            uint16_t  motor7:10;
            uint16_t  motor8:1;	
            uint16_t  motor9:5;
            uint16_t  motor10:10;
            uint16_t  motor11:1;	
            uint16_t  motor12:5;				
        };
        uint8_t data[8];
    };

  			
  

    //报文数据结构
    union PROPELLRE_cm_send2_cmd_t {
        struct PACKED {
           uint16_t  motor1:10;
            uint16_t  motor2:1;	
            uint16_t  motor3:5;	
            uint16_t  motor4:10;
            uint16_t  motor5:1;	
            uint16_t  motor6:5;
            uint16_t  motor7:10;
            uint16_t  motor8:1;	
            uint16_t  motor9:5;
            uint16_t  motor10:10;
            uint16_t  motor11:1;	
            uint16_t  motor12:5;		
        };
        uint8_t data[8];
    };
			
   
  

    //报文数据结构
    union PROPELLRE_cm_send3_cmd_t {
        struct PACKED {
           uint16_t  motor1:10;
            uint16_t  motor2:1;	
            uint16_t  motor3:5;	
            uint16_t  motor4:10;
            uint16_t  motor5:1;	
            uint16_t  motor6:5;
            uint16_t  motor7:10;
            uint16_t  motor8:1;	
            uint16_t  motor9:5;
            uint16_t  motor10:10;
            uint16_t  motor11:1;	
            uint16_t  motor12:5;			
        };
        uint8_t data[8];
    };
    
 
  

    //报文数据结构
    union PROPELLRE_cm_send4_cmd_t {
        struct PACKED {

           uint16_t  motor1:10;
            uint16_t  motor2:1;	
            uint16_t  motor3:5;	
            uint16_t  motor4:10;
            uint16_t  motor5:1;	
            uint16_t  motor6:5;
            uint16_t  motor7:10;
            uint16_t  motor8:1;	
            uint16_t  motor9:5;
            uint16_t  motor10:10;
            uint16_t  motor11:1;	
            uint16_t  motor12:5;			
        };
        uint8_t data[8];
    };

    struct PROPELLRE_CM1_RESERVE_info_t {
        uint16_t speed;					//提升器实际位置
        uint16_t Torque_curr;			//平均牵引力
        uint8_t  volt;
        uint8_t  temp;
        uint8_t  status;
        uint8_t  falut;
        		                        
    } PROPELLRE_CM1_RESERVE_1;

    //封装收到的报文数据
    union PROPELLRE_CM1_RESERVE_t {
        struct PACKED {
        uint16_t speed;					
        uint16_t Torque_curr;			
        uint8_t  volt;
        uint8_t  temp;
        uint8_t  status;
        uint8_t  falut;				           

        };
        uint8_t data[8];
    };

    AP_HAL::CANFrame  PROPELLRE_cmA_frame;
    AP_HAL::CANFrame  PROPELLRE_cmB_frame;
    AP_HAL::CANFrame  PROPELLRE_cmC_frame;
    AP_HAL::CANFrame  PROPELLRE_cmD_frame;
    AP_HAL::CANFrame  PROPELLRE_cmE_frame;

};
