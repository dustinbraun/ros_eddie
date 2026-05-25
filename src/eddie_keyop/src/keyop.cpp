#include <geometry_msgs/Twist.h>

#include "keyop.h"

namespace eddie_keyop
{

	Keyop::Keyop() : translational_vel_(0.0), rotational_vel_(0.0), w_down_(false), s_down_(false), a_down_(false), d_down_(false)
	{
		
	}

	void Keyop::init(ros::NodeHandle& nh, ros::NodeHandle& private_nh)
	{
		if (!private_nh.getParam("max_translational_vel", max_translational_vel_))
		{
			max_translational_vel_ = 0.2;
			ROS_INFO("1");
		}

		if (!private_nh.getParam("max_rotational_vel", max_rotational_vel_))
		{
			max_rotational_vel_ = 0.6;
			ROS_INFO("2");
		}

		if (!private_nh.getParam("repub_period", repub_period_))
		{
			repub_period_ = 0.5;
			ROS_INFO("3");
		}

		cmd_vel_publisher_ = nh.advertise<geometry_msgs::Twist>("/cmd_vel", 25);

		last_pub_ = ros::Time::now();
	}

	void Keyop::onWDown()
	{
		if (!w_down_)
		{
			w_down_ = true;
			updateVel();
		}
	}

	void Keyop::onSDown()
	{
		if (!s_down_)
		{
			s_down_ = true;
			updateVel();
		}
	}

	void Keyop::onADown()
	{
		if (!a_down_)
		{
			a_down_ = true;
			updateVel();
		}
	}

	void Keyop::onDDown()
	{
		if (!d_down_)
		{
			d_down_ = true;
			updateVel();
		}
	}

	void Keyop::onWUp()
	{
		if (w_down_)
		{
			w_down_ = false;
			updateVel();
		}
	}

	void Keyop::onSUp()
	{
		if (s_down_)
		{
			s_down_ = false;
			updateVel();
		}
	}

	void Keyop::onAUp()
	{
		if (a_down_)
		{
			a_down_ = false;
			updateVel();
		}
	}

	void Keyop::onDUp()
	{
		if (d_down_)
		{
			d_down_ = false;
			updateVel();
		}
	}

	void Keyop::updateVel()
	{
		double translational_dir = 0.0;

		if (w_down_ != s_down_)
		{
			if (w_down_)
			{
				translational_dir = 1.0;
			}
			else
			{
				translational_dir = -1.0;
			}
		}

		double translational_vel = translational_dir*max_translational_vel_;

		double rotational_dir = 0.0;

		if (a_down_ != d_down_)
		{
			if (a_down_)
			{
				rotational_dir = 1.0;
			}
			else
			{
				rotational_dir = -1.0;
			}
		}

		double rotational_vel = rotational_dir*max_rotational_vel_;

		if (translational_vel != translational_vel_ || rotational_vel != rotational_vel_)
		{
			translational_vel_ = translational_vel;
			rotational_vel_ = rotational_vel;

			publish();
		}
	}

	void Keyop::publish()
	{
		geometry_msgs::Twist cmd_vel;
		cmd_vel.linear.x = translational_vel_;
		cmd_vel.angular.z = rotational_vel_;
		cmd_vel_publisher_.publish(cmd_vel);

		last_pub_ = ros::Time::now();

		ROS_INFO("pub");
	}

	void Keyop::update()
	{
		if (ros::Time::now().toSec() - last_pub_.toSec() >= repub_period_)
		{
			//ROS_INFO("repub.");
			publish();
		}
	}

} // namespace eddie_keyop