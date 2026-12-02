#ifndef STATUS_WORD_HANDLER_H_
#define STATUS_WORD_HANDLER_H_
#include "canopen/command.h"
#include "value.h"
#include "device.h"

class StatusWordHandler
{

public:
    explicit StatusWordHandler(std::shared_ptr<kaco::Device> device, uint8_t id);
    ~StatusWordHandler();
    State402::InternalState handleStatusWord(const kaco::Value &value);
    int transition_next(bool uptransition);

    int switchStates(const State402::InternalState &from, const State402::InternalState &to);

    int waitForSetTarget(const double &);
    void waitForUnSetTarget(const double &timeout);
    bool checkTargetReached();
    bool hasReceivedState() const;
    State402 m_state;
    void setState(State402::InternalState state);

private:
    uint16_t m_status_word;
    std::shared_ptr<kaco::Device> m_device;
    boost::mutex mutex_;
    uint8_t m_id;

    const uint16_t m_target_reached_bit = (1 << 10);

    bool m_received_state;
};

#endif