#pragma once
#include <ros/ros.h>
#include <string>

template <typename T, typename U>
class LatchedPublisher
{
public:
    LatchedPublisher(ros::NodeHandle &nh, T initial, std::string topic, std::function<U(T &)> gen_msg)
    {
        publisher = nh.advertise<U>(topic, 5, true);
        this->gen_msg = gen_msg;
        U msg = this->gen_msg(initial);
        publisher.publish(msg);
        old_data = initial;
    }
    void publish(T data)
    {
        if (old_data == data)
        {
            return;
        }
        U msg = gen_msg(data);
        publisher.publish(msg);
        old_data = data;
    }

private:
    T old_data;
    std::function<U(T &)> gen_msg;
    ros::Publisher publisher;
};

template <typename T, typename U>
class StatusServicePoll
{
public:
    StatusServicePoll(ros::NodeHandle &nh, T default_result, std::string srv_topic, std::function<U()> gen_msg, std::function<T(U &)> gen_result)
    {
        timer = nh.createTimer(ros::Duration(0.5), std::bind(&StatusServicePoll::callback, this));
        service_client = nh.serviceClient<U>(srv_topic);
        this->default_result = default_result;
        this->gen_msg = gen_msg;
        this->gen_result = gen_result;
    }

    T get_result()
    {
        return result;
    }

private:
    void callback()
    {
        U msg = gen_msg();
        bool res = service_client.call(msg);

        result = res? gen_result(msg) : default_result;
    }

    ros::Timer timer;
    ros::ServiceClient service_client;

    T result;
    T default_result;

    std::function<U()> gen_msg;
    std::function<T(U &)> gen_result;
};