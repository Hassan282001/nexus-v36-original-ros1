#include "modbus_interface.h"
#include <ros/console.h>

ModbusInterface::ModbusInterface() {}
ModbusInterface::~ModbusInterface()
{
    if (m_plc != NULL)
    {
        modbus_flush(m_plc);
        modbus_close(m_plc);
        modbus_free(m_plc);

        m_plc = NULL;
    }
}

void ModbusInterface::disconnectFromPLC()
{
    if (m_plc != NULL)
    {
        modbus_flush(m_plc);
        modbus_close(m_plc);
        modbus_free(m_plc);

        m_plc = NULL;
    }
}

void ModbusInterface::writeRegister(int addr, int value)
{
    assert(m_connected);
    int rc;
    {
        std::lock_guard<std::mutex> lock(read_write_mutex);
        rc = modbus_write_register(m_plc, addr, value);
    }

    if (rc == -1)
    {
        ROS_FATAL_STREAM("Failed to write register " << addr << " error: " << modbus_strerror(errno));
    }
}

void ModbusInterface::readRegister(int addr, int nb, uint16_t *temp)
{

    assert(m_connected);
    int rc;
    {

        std::lock_guard<std::mutex> lock(read_write_mutex);
        rc = modbus_read_registers(m_plc, addr, nb, temp);
    }
    if (rc == -1)
    {
        ROS_FATAL_STREAM("Failed to read register " << addr << " error: " << modbus_strerror(errno));
        
    }
}

void ModbusInterface::connectToPLC(const std::string &ip_address, const int port)
{
    assert(!m_connected);

    m_ip_address = ip_address;
    m_port = port;

    int rc;

    {

        std::lock_guard<std::mutex> lock(read_write_mutex);

        m_plc = modbus_new_tcp(m_ip_address.c_str(), m_port);
        if (m_plc == NULL)
        {
            throw std::runtime_error(modbus_strerror(errno));
        }

        uint32_t old_response_to_sec;
        uint32_t old_response_to_usec;

        /* Save original timeout */
        modbus_get_response_timeout(m_plc, &old_response_to_sec, &old_response_to_usec);
        ROS_INFO_STREAM("Original ModBus TimeOut " << (unsigned)old_response_to_sec << ' ' << (unsigned)old_response_to_usec);

        // Set the response timeout to 10 seconds
        uint32_t response_timeout_sec = 10;
        uint32_t response_timeout_usec = 0;

        if (modbus_set_response_timeout(m_plc, response_timeout_sec, response_timeout_usec) == -1) {
            fprintf(stderr, "Unable to set response timeout: %s\n", modbus_strerror(errno));
            modbus_close(m_plc);
            modbus_free(m_plc);
            throw std::runtime_error(modbus_strerror(errno));
        }

        modbus_get_response_timeout(m_plc, &old_response_to_sec, &old_response_to_usec);
        ROS_INFO_STREAM("New ModBus TimeOut " << (unsigned)old_response_to_sec << ' ' << (unsigned)old_response_to_usec);

        rc = modbus_connect(m_plc);

        if (rc == -1)
        {
            ROS_FATAL("Failed to connect to PLC");
            throw std::runtime_error(modbus_strerror(rc));
        }

        ROS_INFO("Connection to PLC established");
        m_connected = true;
    }
}

ModbusInterface *ModbusInterface::s_instance = 0;
