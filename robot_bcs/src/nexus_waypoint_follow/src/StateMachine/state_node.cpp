#include "StateMachine/state_node.hpp"

StateNode::StateNode(NAVIGATION_STATE state, std::function<NAVIGATION_STATE()> node_action)
{
    _state = state;
    _node_action = node_action;
}
NAVIGATION_STATE StateNode::execute()
{
    return _node_action();
}