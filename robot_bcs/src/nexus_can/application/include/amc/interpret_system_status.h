#ifndef INTERPRET_SYSTEM_STATUS_H_
#define INTERPRET_SYSTEM_STATUS_H_

#include <cstdint>
#include <math.h>
#include <string>

static constexpr double SF1_physical_to_drive = pow(2, 14);
static constexpr double SF1_drive_to_physical = 1.0 / SF1_physical_to_drive;

double encoder_health_conversion(const int16_t val);
double encoder_sincos_error_window_conversion(const uint16_t val);
double encoder_sin_input_conversion(const int16_t val);
double encoder_cos_input_conversion(const int16_t val);

std::string interpret_encoder_fault_word_endat(const int16_t val, uint8_t node_id, bool &running_error);

std::string interpret_event_action_status(const uint16_t val, uint8_t node_id, bool &running_error);

std::string interpret_drive_protection_status(const uint16_t val, uint8_t node_id, bool &running_error);
std::string interpret_system_protection_status(const uint16_t val, uint8_t node_id, bool &running_error);
std::string interpret_system_status_1(const uint16_t val, uint8_t, bool &running_error);

std::string interpret_system_status_2(const uint16_t val, uint8_t, bool &running_error);

std::string interpret_system_status_3(const uint16_t val, uint8_t, bool &running_error);

#endif