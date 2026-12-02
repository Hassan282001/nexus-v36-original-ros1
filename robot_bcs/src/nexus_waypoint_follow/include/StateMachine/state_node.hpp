#pragma once
#include <functional>
#include "Controller/navigation_controller.hpp"
#include <string>
#include "navigation_blackboard.hpp"

class StateNode
{
public:
    StateNode(NAVIGATION_STATE state, std::function<NAVIGATION_STATE()>
                                          node_action);
    NAVIGATION_STATE execute();

private:
    NAVIGATION_STATE _state;
    std::function<NAVIGATION_STATE()> _node_action;
};