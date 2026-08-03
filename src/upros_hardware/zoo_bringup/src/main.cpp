#include <ros/ros.h>
#include "zoo_bringup/base_driver.h"

int main(int argc, char *argv[])
{
    ros::init(argc, argv, "zoo_driver");

    BaseDriver *driver = BaseDriver::Instance();
    if (!driver->ready())
    {
        ROS_FATAL("zoo_driver startup failed");
        return 1;
    }
    driver->work_loop();

    return 0;
}
