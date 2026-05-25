#include "controller.h"
#include "exceptions.h"

int main(int argc, char** argv)
{
	ros::init(argc, argv, "eddie_controller");
	ros::NodeHandle nh;
	ros::NodeHandle private_nh("~");

	try
	{
		eddie_controller::Controller controller;
		controller.init(nh, private_nh);
		ros::spin();
	}
	catch(const eddie_controller::Exception& except)
	{
		ROS_FATAL("Failed to initialize the controller.");
	}

	return 0;
}