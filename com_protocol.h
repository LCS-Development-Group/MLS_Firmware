#pragma once
#include "inttypes.h"

namespace COM_PROTOCOL
{
    /*
        Frame structure:
        Start [2B] + TRANSACT_ID [1B] + OPCODE [1B] + REGISTER [1B] + DATA [4B] + CRC-16 [2B] (payload only)
    */
    constexpr uint8_t START_BYTES[]={0xAA, 0x55};
    constexpr uint8_t FRAME_SIZE=11;
    constexpr uint8_t PAYLOAD_SIZE=7;
    constexpr uint8_t PROMPTED_TID_RANGE=0x7F;
    
    enum class OPCODE: uint8_t
    {
        READ_REQ    =0xA0,
        READ_ACK    =0xA1,
        READ_NACK   =0xA2,
        WRITE_REQ   =0xA3,
        WRITE_ACK   =0xA4,
        WRITE_NACK  =0xA5,
        UNPROMPTED  =0xA6,
        //...
        INVALID     =0x00,
        NOP         =0xff
    };

    enum class REGISTER: uint8_t
    {
        COMMAND     =0xA0,
        STATUS      =0xA1,

        FREQ        =0xB0,
        AMPL        =0xB1,
        LLIM        =0xB2,
        ULIM        =0xB3,
        CENTER      =0xB4,
        SCREW       =0xB5,
        SERVO_0_ANG =0xC0,

        //...
        INVALID     =0x00,
        NOP         =0xff
    };

    enum class COMMAND: uint32_t
    {
        ESTOP               =0xCAB0,
        EESTOP              =0xCAB1,
        START_OSC           =0xCAB2,
        STOP_OSC            =0xCAB3,
        PICK_UP             =0xCAB4,
        PARK                =0xCAB5,
        START_PROCEDURE     =0xCAB6,
        STOP_PROCEDURE      =0xCAB7,
        RESET               =0xCAB8,
        //...
        INVALID             =0x0000,
        NOP                 =0xffff
    };


    enum class SPECIAL_DATA: uint32_t
    {
        NOP     =0xffff
    };

    enum class STATE_CODE: uint32_t
    {
        UNKNOWN     =0xCA00,
        IDLE        =0xCA01, 
        OSCILATING  =0xCA02, 
        OSC_START   =0xCA03,
        POSITIONING =0xCA04,
        PARKING     =0xCA05,
        PARKED      =0xCA06,
        FAULT       =0xCA07,
        CALIBRATION =0xCA08,
    };
}
