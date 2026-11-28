#include "rclcpp/rclcpp.hpp"

class KinematicsNode : public rclcpp::Node 
{

public:
    KinematicsNode() : Node("kinematics_node") 
    {

    }



private:

};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<KinematicsNode>(); 
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
