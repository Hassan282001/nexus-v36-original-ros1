#ifndef ERROR_CLASS_H_
#define ERROR_CLASS_H_

#include "ValToString.h"
#include <ros/console.h>
#include "modbus_interface.h"
#include <vector>
#include <unordered_map>
#include <algorithm>

void clear_map(std::unordered_map<std::string, bool> &map);
void set_error_map(std::unordered_map<std::string, bool> &error_map, const std::vector<std::string> &arr);
void mask_map(std::unordered_map<std::string, bool> &error_map, std::unordered_map<std::string, bool> &mask_map);
bool any_true(const std::unordered_map<std::string, bool> &map);

class ClassError
{

    static ClassError *s_instance;

public:
    static ClassError *instance()
    {
        if (!s_instance)
            s_instance = new ClassError;
        return s_instance;
    }

    bool class_1;
    bool class_2;
    bool class_3;
    uint8_t error_class;

    std::unordered_map<std::string, bool> m_class1_mask_map;
    std::unordered_map<std::string, bool> m_class2_mask_map;
    std::unordered_map<std::string, bool> m_class3_mask_map;
    std::unordered_map<std::string, bool> m_class1_error_map;
    std::unordered_map<std::string, bool> m_class2_error_map;
    std::unordered_map<std::string, bool> m_class3_error_map;

    std::map<uint8_t, std::vector<std::string>> m_register_strings;

    ClassError();

    const std::map<uint8_t, std::vector<std::string>> &getRegisterStrings();

    bool populateClassError(const std::map<uint8_t, std::vector<std::string>> &register_strings);

    std::string display();

    void setClass1Mask();
    void setClass2Mask();
    void setClass3Mask();
};

void populateClass1Map(std::unordered_map<std::string, bool> &map);
void populateClass2Map(std::unordered_map<std::string, bool> &map);
void populateClass3Map(std::unordered_map<std::string, bool> &map);

#endif