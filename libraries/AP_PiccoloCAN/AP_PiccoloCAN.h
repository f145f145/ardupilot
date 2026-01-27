/*
 * This file is free software: you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the
 * Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This file is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program.  If not, see <http://www.gnu.org/licenses/>.
 *
 * Author: Oliver Walters / Currawong Engineering Pty Ltd
 */

#pragma once

#include <AP_HAL/AP_HAL.h>
#include <AP_CANManager/AP_CANDriver.h>

#include <AP_Param/AP_Param.h>
#include <AP_ESC_Telem/AP_ESC_Telem_Backend.h>

#include "AP_PiccoloCAN_Device.h"
#include "AP_PiccoloCAN_ESC.h"
#include "AP_PiccoloCAN_ECU.h"
#include "AP_PiccoloCAN_Servo.h"
#include <AP_EFI/AP_EFI_Currawong_ECU.h>

#if HAL_PICCOLO_CAN_ENABLE

#define PICCOLO_MSG_RATE_HZ_MIN 1
#define PICCOLO_MSG_RATE_HZ_MAX 500
#define PICCOLO_MSG_RATE_HZ_DEFAULT 50
#define PICCOLO_MAX_NUM_ESCS 16

class AP_PiccoloCAN : public AP_CANDriver, public AP_ESC_Telem_Backend
{
public:
    AP_PiccoloCAN();
    ~AP_PiccoloCAN();

    /* Do not allow copies */
    CLASS_NO_COPY(AP_PiccoloCAN);

    static const struct AP_Param::GroupInfo var_info[];

    // Return PiccoloCAN from @driver_index or nullptr if it's not ready or doesn't exist
    static AP_PiccoloCAN *get_pcan(uint8_t driver_index);

    // initialize PiccoloCAN bus
    void init(uint8_t driver_index, bool enable_filters) override;
    bool add_interface(AP_HAL::CANIface* can_iface) override;

    // called from SRV_Channels
    void update();

    // send ESC telemetry messages over MAVLink
    void send_esc_telemetry_mavlink(uint8_t mav_chan);

    // return true if a particular servo is 'active' on the Piccolo interface
    bool is_servo_channel_active(uint8_t chan);

    // return true if a particular ESC is 'active' on the Piccolo interface
    bool is_esc_channel_active(uint8_t chan);

    // return true if a particular servo has been detected on the CAN interface
    bool is_servo_present(uint8_t chan, uint64_t timeout_ms = 2000);

    // return true if a particular ESC has been detected on the CAN interface
    bool is_esc_present(uint8_t chan, uint64_t timeout_ms = 2000);

    // return true if a particular servo is enabled
    bool is_servo_enabled(uint8_t chan);

    // return true if a particular ESC is enabled
    bool is_esc_enabled(uint8_t chan);

    // test if the Piccolo CAN driver is ready to be armed
    bool pre_arm_check(char* reason, uint8_t reason_len);

private:

    // loop to send output to ESCs in background thread
    void loop();

    // write frame on CAN bus, returns true on success
    bool write_frame(AP_HAL::CANFrame &out_frame, uint64_t timeout);

    // read frame on CAN bus, returns true on succses
    bool read_frame(AP_HAL::CANFrame &recv_frame, uint64_t timeout);

    // send ESC commands over CAN
    void send_esc_messages(void);

    // interpret an ESC message received over CAN
    bool handle_esc_message(AP_HAL::CANFrame &frame);

    // send servo commands over CAN
    void send_servo_messages(void);

    void send_CMA_messages();
    void send_CMB_messages();
    void send_CMC_messages();
    void send_CMD_messages();
    uint16_t motor_speed(double pwm,int forward);
    // interpret a servo message received over CAN
    bool handle_servo_message(AP_HAL::CANFrame &frame);

#if AP_EFI_CURRAWONG_ECU_ENABLED
    void send_ecu_messages(void);

    // interpret an ECU message received over CAN
    bool handle_ecu_message(AP_HAL::CANFrame &frame);
#endif
    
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



    bool _initialized;
    char _thread_name[16];
    uint8_t _driver_index;
    AP_HAL::CANIface* _can_iface;
    HAL_BinarySemaphore sem_handle;
    uint16_t update_count; 

    AP_PiccoloCAN_Servo _servos[PICCOLO_CAN_MAX_NUM_SERVO];
    AP_PiccoloCAN_ESC _escs[PICCOLO_CAN_MAX_NUM_ESC];

    struct CurrawongECU_Info_t {
        float command;
        bool newCommand;
    } _ecu_info;
    uint16_t  PROPELLRE_CM_speed[PICCOLO_MAX_NUM_ESCS];				
    uint8_t   PROPELLRE_CM_fower[PICCOLO_MAX_NUM_ESCS];			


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
    // Piccolo CAN parameters
    AP_Int32 _esc_bm;       //! ESC selection bitmask
    AP_Int16 _esc_hz; 
    AP_Int32 _can_hz;        //! ESC update rate (Hz)

    AP_Int32 _srv_bm;       //! Servo selection bitmask
    AP_Int16 _srv_hz;       //! Servo update rate (Hz)

    AP_Int16 _ecu_id;        //! ECU Node ID
    AP_Int16 _ecu_hz;       //! ECU update rate (Hz)
    AP_Int8  _motor_reverse[16];
    uint16_t _scaled_output[16];
    HAL_Semaphore _telem_sem;
};

#endif // HAL_PICCOLO_CAN_ENABLE
