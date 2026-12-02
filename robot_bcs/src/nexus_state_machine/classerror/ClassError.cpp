#include "ClassError.h"

void clear_map(std::unordered_map<std::string, bool> &map)
{
    std::unordered_map<std::string, bool>::iterator it = map.begin();
    while (it != map.end())
    {
        it->second = false;
        ++it;
    }
}

void print_error_map(const std::unordered_map<std::string, bool> &error_map)
{

    std::unordered_map<std::string, bool>::const_iterator it = error_map.begin();
    while (it != error_map.end())
    {
        if (it->second)
            std::cout << it->first << '\n';
        ++it;
    }
}
void set_error_map(std::unordered_map<std::string, bool> &error_map, const std::vector<std::string> &vec)
{

    std::unordered_map<std::string, bool>::iterator it = error_map.begin();

    while (it != error_map.end())
    {
        it->second = std::count(vec.begin(), vec.end(), it->first);
        ++it;
    }
}

void mask_map(std::unordered_map<std::string, bool> &error_map, std::unordered_map<std::string, bool> &mask_map)
{
    std::unordered_map<std::string, bool>::iterator mask_map_it = mask_map.begin();

    while (mask_map_it != mask_map.end())
    {
        error_map[mask_map_it->first] = mask_map_it->second == false ? error_map[mask_map_it->first] : false;
        ++mask_map_it;
    }
}

void set_mask(std::unordered_map<std::string, bool> &mask_map, std::string key, bool val)
{

    if (mask_map.find(key) == mask_map.end())
    {
        std::string error_msg = "Trying to set non-existent key " + key;
        throw std::runtime_error(error_msg);
    }

    mask_map[key] = val;
}

bool any_true(const std::unordered_map<std::string, bool> &map)
{

    std::unordered_map<std::string, bool>::const_iterator it = map.begin();
    while (it != map.end())
    {
        if (it->second)
            return true;
        ++it;
    }
    return false;
}

ClassError::ClassError()
{

    populateClass1Map(m_class1_error_map);
    populateClass1Map(m_class1_mask_map);

    populateClass2Map(m_class2_error_map);
    populateClass2Map(m_class2_mask_map);

    populateClass3Map(m_class3_error_map);
    populateClass3Map(m_class3_mask_map);
}

bool ClassError::populateClassError(const std::map<uint8_t, std::vector<std::string>> &register_strings)
{

    m_register_strings = register_strings;

    uint16_t r87_data = 0;

    ModbusInterface::instance()->readRegister(87, 1, &r87_data);

    this->class_1 = CHECK_BIT(r87_data, 1);
    this->class_2 = CHECK_BIT(r87_data, 2);
    this->class_3 = CHECK_BIT(r87_data, 3);

    this->error_class = 0;

    if (this->class_1)
    {
        this->error_class = 1;
        set_error_map(m_class1_error_map, m_register_strings[1]);
        mask_map(m_class1_error_map, m_class1_mask_map);
    }
    else
    {
        clear_map(m_class1_error_map);
        clear_map(m_class1_mask_map);
    }

    if (this->class_2)
    {
        this->error_class = 2;
        set_error_map(m_class2_error_map, m_register_strings[2]);
        mask_map(m_class2_error_map, m_class2_mask_map);
    }
    else
    {
        clear_map(m_class2_error_map);
        clear_map(m_class2_mask_map);
    }

    if (this->class_3)
    {
        this->error_class = 3;
        set_error_map(m_class3_error_map, m_register_strings[3]);
        mask_map(m_class3_error_map, m_class3_mask_map);
    }
    else
    {

        clear_map(m_class3_error_map);
        clear_map(m_class3_mask_map);
    }

    if (any_true(m_class1_error_map) || any_true(m_class2_error_map) || any_true(m_class3_error_map))
        return true;
    else
        return false;
}

void setMask(std::unordered_map<std::string, bool> &error_map,
             std::unordered_map<std::string, bool> &mask_map)
{
    std::unordered_map<std::string, bool>::iterator it = error_map.begin();
    while (it != error_map.end())
    {
        if (it->second)
        {
            set_mask(mask_map, it->first, true);
        }
        ++it;
    }

    print_error_map(mask_map);
}

void ClassError::setClass1Mask()
{
    setMask(m_class1_error_map, m_class1_mask_map);
}

void ClassError::setClass2Mask()
{
    setMask(m_class2_error_map, m_class2_mask_map);
}

void ClassError::setClass3Mask()
{
    setMask(m_class3_error_map, m_class3_mask_map);
}

const std::map<uint8_t, std::vector<std::string>> &ClassError::getRegisterStrings()
{
    return m_register_strings;
}

std::string ClassError::display()
{
    std::string d = "";
    if (class_1)
        d += "/CLASS_1";
    if (class_2)
        d += "/CLASS_2";
    if (class_3)
        d += "/CLASS_3";
    d += "\nPriority: ";
    d += std::to_string(error_class);

    ROS_INFO_STREAM(d);

    if (m_register_strings[1].size())
        ROS_INFO("C1: ");
    for (const auto &j : m_register_strings[1])
    {
        ROS_INFO_STREAM(("/" + j + "/"));
    }
    if (m_register_strings[2].size())
        ROS_INFO("C2: ");
    for (const auto &j : m_register_strings[2])
    {
        ROS_INFO_STREAM(("/" + j + "/"));
    }
    if (m_register_strings[3].size())
        ROS_INFO("C3: ");
    for (const auto &j : m_register_strings[3])
    {
        ROS_INFO_STREAM(("/" + j + "/"));
    }

    return d;
}

void populateClass1Map(std::unordered_map<std::string, bool> &map)
{

    assert(map.size() == 0);
    map["D1_BLOW_OFF_FAIL"] = false;
    map["D2_BLOW_OFF_FAIL"] = false;
    map["D3_BLOW_OFF_FAIL"] = false;
    map["D1_GRIP_OPEN_FAIL"] = false;
    map["D2_GRIP_OPEN_FAIL"] = false;
    map["D3_GRIP_OPEN_FAIL"] = false;
    map["D1_GRIP_CLOSE_FAIL"] = false;
    map["D2_GRIP_CLOSE_FAIL"] = false;
    map["D3_GRIP_CLOSE_FAIL"] = false;
}

void populateClass2Map(std::unordered_map<std::string, bool> &map)
{
    assert(map.size() == 0);
    map["BATTERY_LOW"] = false;
    map["D1_BRAKE_OFF_FAIL"] = false;
    map["D2_BRAKE_OFF_FAIL"] = false;
    map["D3_BRAKE_OFF_FAIL"] = false;
    map["D1_OFF_FAIL"] = false;
    map["D2_OFF_FAIL"] = false;
    map["D3_OFF_FAIL"] = false;
    map["D1_GRIPVOLTAGE_OFF_FAIL"] = false;
    map["D2_GRIPVOLTAGE_OFF_FAIL"] = false;
    map["D3_GRIPVOLTAGE_OFF_FAIL"] = false;
    map["DELTA_LOGIC_OFF_FAIL"] = false;
    map["BARLIGHT1_OFF_FAIL"] = false;
    map["BARLIGHT2_OFF_FAIL"] = false;
    map["POE1_OFF_FAIL"] = false;
    map["DRIVE_FR_OFF_FAIL"] = false;
    map["DRIVE_FL_OFF_FAIL"] = false;
    map["DRIVE_RR_OFF_FAIL"] = false;
    map["DRIVE_RL_OFF_FAIL"] = false;
    map["DRIVE_LOGIC_OFF_FAIL"] = false;
    map["STEERING_OFF_FAIL"] = false;
    map["COMPRESSOR_OFF_FAIL"] = false;
    map["COMPRESSOR_PURGE_OFF_FAIL"] = false;
    map["WPS_HEIGHT_OFF_FAIL"] = false;
    map["D1_BLOW_ON_FAIL"] = false;
    map["D2_BLOW_ON_FAIL"] = false;
    map["D3_BLOW_ON_FAIL"] = false;
    map["D1_BRAKE_ON_FAIL"] = false;
    map["D2_BRAKE_ON_FAIL"] = false;
    map["D3_BRAKE_ON_FAIL"] = false;
    map["D1_ON_FAIL"] = false;
    map["D2_ON_FAIL"] = false;
    map["D3_ON_FAIL"] = false;
    map["D1_GRIPVOLTAGE_ON_FAIL"] = false;
    map["D2_GRIPVOLTAGE_ON_FAIL"] = false;
    map["D3_GRIPVOLTAGE_ON_FAIL"] = false;
    map["BARLIGHT1_ON_FAIL"] = false;
    map["BARLIGHT2_ON_FAIL"] = false;
    map["DRIVE_FR_ON_FAIL"] = false;
    map["DRIVE_FL_ON_FAIL"] = false;
    map["DRIVE_RR_ON_FAIL"] = false;
    map["DRIVE_RL_ON_FAIL"] = false;
    map["DRIVE_LOGIC_ON_FAIL"] = false;
    map["STEERING_ON_FAIL"] = false;
    map["COMPRESSOR_ON_FAIL"] = false;
    map["RCS_ON_FAIL"] = false;
    map["COMPRESSOR_PURGE_ON_FAIL"] = false;
    map["WPS_HEIGHT_ON_FAIL"] = false;
    map["LIDAR_OFF_FAIL"] = false;
}

void populateClass3Map(std::unordered_map<std::string, bool> &map)
{
    assert(map.size() == 0);
    map["PNEUMATIC_PRESSURE_LOW"] = false;
    map["E_STOP_PRESSED"] = false;
    map["BCS_OFF_FAIL"] = false;
    map["RCS_OFF_FAIL"] = false;
    map["DIGITAL_ESTOP"] = false;
}

ClassError *ClassError::s_instance = 0;
