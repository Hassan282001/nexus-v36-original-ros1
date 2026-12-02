#ifndef EMCY_INTERPRET_H
#define EMCY_INTERPRET_H
#include <cstdint>
#include <vector>
#include <string>
// http://www.byteme.org.uk/canopenparent/canopen/emergency-messages-canopen/
void interpret_emcy(const std::vector<uint8_t> &value, uint8_t id, std::string &m_error_message);

#endif