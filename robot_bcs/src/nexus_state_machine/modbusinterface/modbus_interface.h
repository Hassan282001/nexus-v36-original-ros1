#ifndef MODBUS_INTERFACE_H_
#define MODBUS_INTERFACE_H_

#include <modbus/modbus.h>
#include <memory>
#include <assert.h>
#include <mutex>
#include <stdexcept>
#include <iostream>

class ModbusInterface
{
    static ModbusInterface *s_instance;

private:
    modbus_t *m_plc;
    bool m_connected = false;
    mutable std::mutex read_write_mutex;
    std::string m_ip_address;
    int m_port;
    
public:
    ModbusInterface();
    ~ModbusInterface();

    static ModbusInterface *instance()
    {
        if (!s_instance)
            s_instance = new ModbusInterface;
        return s_instance;
    }

    void writeRegister(int addr, int value);
    void readRegister(int addr, int nb, uint16_t *temp);
    void connectToPLC(const std::string &ip_address, const int port);
    void disconnectFromPLC();
};

#endif