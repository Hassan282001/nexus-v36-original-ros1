#include "canopen/emcy_interpret.h"
#include <iostream>
#include "utility/check_bit.h"
#include <ros/console.h>

void interpret_emcy(const std::vector<uint8_t> &value, uint8_t id, std::string &message)
{

    switch (value[1])
    {
    case 0x10:
        message += "[EMCY]: Node: " + std::to_string(id) + " Generic Error";
        break;
    case 0x20:
        message += "[EMCY]: Node: " + std::to_string(id) + " Current";
        break;
    case 0x21:
        message += "[EMCY]: Node: " + std::to_string(id) + " Current device input side";
        break;
    case 0x22:
        message += "[EMCY]: Node: " + std::to_string(id) + " Current inside the device";
        break;
    case 0x23:
        message += "[EMCY]: Node: " + std::to_string(id) + " Current device output side";
        break;
    case 0x30:
        message += "[EMCY]: Node: " + std::to_string(id) + " Voltage";
        break;
    case 0x31:
        message += "[EMCY]: Node: " + std::to_string(id) + " Mains Voltage";
        break;
    case 0x32:
        message += "[EMCY]: Node: " + std::to_string(id) + " Voltage inside the device";
        break;
    case 0x33:
        message += "[EMCY]: Node: " + std::to_string(id) + " Output Voltage";
        break;
    case 0x40:
        message += "[EMCY]: Node: " + std::to_string(id) + " Temperature";
        break;
    case 0x41:
        message += "[EMCY]: Node: " + std::to_string(id) + " Ambient Temperature";
        break;
    case 0x42:
        message += "[EMCY]: Node: " + std::to_string(id) + " Device Temperature";
        break;
    case 0x50:
        message += "[EMCY]: Node: " + std::to_string(id) + " Device Hardware";
        break;
    case 0x60:
        message += "[EMCY]: Node: " + std::to_string(id) + " Device Software";
        break;
    case 0x61:
        message += "[EMCY]: Node: " + std::to_string(id) + " Internal Software";
        break;
    case 0x62:
        message += "[EMCY]: Node: " + std::to_string(id) + " User Software";
        break;
    case 0x63:
        message += "[EMCY]: Node: " + std::to_string(id) + " Data Set";
        break;
    case 0x70:
        message += "[EMCY]: Node: " + std::to_string(id) + " Additional Modules";
        break;
    case 0x80:
        message += "EMCY: Node: " + std::to_string(id) + " Monitoring";
        break;
    case 0x81:
        if (value[0] == 0x10)
        {
            message += "[EMCY]: Node: " + std::to_string(id) + " CAN Overrun (Objects lost)";
        }
        else if (value[0] == 0x20)
        {
            message += "[EMCY]: Node: " + std::to_string(id) + " CAN in Error Passive Mode";
        }
        else if (value[0] == 0x30)
        {
            message += "[EMCY]: Node: " + std::to_string(id) + " Life Guard Error or Heartbeat Error";
        }
        else if (value[0] == 0x40)
        {
            message += "[EMCY]: Node: " + std::to_string(id) + " Recovered from bus off";
        }
        else if (value[0] == 0x50)
        {
            message += "[EMCY]: Node: " + std::to_string(id) + " CAN-ID collision";
        }
        break;
    case 0x82:
        if (value[0] == 0x10)
        {
            message += "[EMCY]: Node: " + std::to_string(id) + " PDO not processed due to length error";
        }
        else if (value[0] == 0x20)
        {
            message += "[EMCY]: Node: " + std::to_string(id) + " PDO length exceeded";
        }
        else if (value[0] == 0x30)
        {
            message += "[EMCY]: Node: " + std::to_string(id) + " DAM MPDO not processed destination object not available";
        }
        else if (value[0] == 0x40)
        {
            message += "[EMCY]: Node: " + std::to_string(id) + " Unexpected SYNC data length";
        }
        else if (value[0] == 0x50)
        {
            message += "[EMCY]: Node: " + std::to_string(id) + " RPDO timeout";
        }
        break;
    case 0x90:
        message += "[EMCY]: Node: " + std::to_string(id) + " External Error";
        break;
    case 0xF0:
        message += "[EMCY]: Node: " + std::to_string(id) + " Additional Functions";
        break;
    case 0xFF:
        message += "[EMCY]: Node: " + std::to_string(id) + " Device specific";
        break;
    default:
        break;
    }

    if (CHECK_BIT(value[2], 0)){
        message += ": Generic Error";
    }

    if (CHECK_BIT(value[2], 1)){ 
        message += ": Current";
    }
        
    if (CHECK_BIT(value[2], 2)){
        message += ": Voltage";
    }

    if (CHECK_BIT(value[2], 3)){
        message += ": Temperature";
    }

    if (CHECK_BIT(value[2], 4)) {
        message += ": Communication error (overrun error state)";
    }

    if (CHECK_BIT(value[2], 5)){ 
        message += ": Device Profile Specific";
    }
    if (CHECK_BIT(value[2], 7)){
        message += ": Manufacturer specific";
    }
}