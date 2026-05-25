#include "controller.h"
#include "driver1_3.h"
#include "exceptions.h"

namespace eddie_controller
{
	Controller::Controller() : driver_(nullptr)
	{

	}

	Controller::~Controller()
	{
		if (driver_ != nullptr)
		{
			delete driver_;
		}
	}

	void Controller::init(ros::NodeHandle& nh, ros::NodeHandle& private_nh)
	{
		cmd_vel_subscriber_ = nh.subscribe("cmd_vel", 1, &Controller::cmdVELSubscriberCallback, this);

		cmd_service_ = nh.advertiseService("cmd", &Controller::cmdServiceCallback, this);

		cmd_hwver_service_ = nh.advertiseService("cmd_hwver", &Controller::cmdHWVERServiceCallback, this);

		cmd_ver_service_ = nh.advertiseService("cmd_ver", &Controller::cmdVERServiceCallback, this);
		
		cmd_verb_service_ = nh.advertiseService("cmd_verb", &Controller::cmdVERBServiceCallback, this);
		
		cmd_watch_service_ = nh.advertiseService("cmd_watch", &Controller::cmdWATCHServiceCallback, this);
		
		cmd_blnk_service_ = nh.advertiseService("cmd_blnk", &Controller::cmdBLNKServiceCallback, this);
		
		cmd_in_service_ = nh.advertiseService("cmd_in", &Controller::cmdINServiceCallback, this);
		
		cmd_out_service_ = nh.advertiseService("cmd_out", &Controller::cmdOUTServiceCallback, this);
		
		cmd_low_service_ = nh.advertiseService("cmd_low", &Controller::cmdLOWServiceCallback, this);
		
		cmd_high_service_ = nh.advertiseService("cmd_high", &Controller::cmdHIGHServiceCallback, this);
		
		cmd_ins_service_ = nh.advertiseService("cmd_ins", &Controller::cmdINSServiceCallback, this);
		
		cmd_outs_service_ = nh.advertiseService("cmd_outs", &Controller::cmdOUTSServiceCallback, this);
		
		cmd_lows_service_ = nh.advertiseService("cmd_lows", &Controller::cmdLOWSServiceCallback, this);
		
		cmd_highs_service_ = nh.advertiseService("cmd_highs", &Controller::cmdHIGHSServiceCallback, this);
		
		cmd_read_service_ = nh.advertiseService("cmd_read", &Controller::cmdREADServiceCallback, this);
		
		cmd_spng_service_ = nh.advertiseService("cmd_spng", &Controller::cmdSPNGServiceCallback, this);
		
		cmd_sgp_service_ = nh.advertiseService("cmd_sgp", &Controller::cmdSGPServiceCallback, this);
		
		cmd_go_service_ = nh.advertiseService("cmd_go", &Controller::cmdGOServiceCallback, this);
		
		cmd_gospd_service_ = nh.advertiseService("cmd_gospd", &Controller::cmdGOSPDServiceCallback, this);
		
		cmd_stop_service_ = nh.advertiseService("cmd_stop", &Controller::cmdSTOPServiceCallback, this);
		
		cmd_trvl_service_ = nh.advertiseService("cmd_trvl", &Controller::cmdTRVLServiceCallback, this);
		
		cmd_turn_service_ = nh.advertiseService("cmd_turn", &Controller::cmdTURNServiceCallback, this);
		
		cmd_acc_service_ = nh.advertiseService("cmd_acc", &Controller::cmdACCServiceCallback, this);
		
		cmd_spd_service_ = nh.advertiseService("cmd_spd", &Controller::cmdSPDServiceCallback, this);
		
		cmd_head_service_ = nh.advertiseService("cmd_head", &Controller::cmdHEADServiceCallback, this);
		
		cmd_dist_service_ = nh.advertiseService("cmd_dist", &Controller::cmdDISTServiceCallback, this);
		
		cmd_rst_service_ = nh.advertiseService("cmd_rst", &Controller::cmdRSTServiceCallback, this);

		std::string port_name;
		if (!private_nh.getParam("port_name", port_name))
		{
			port_name = "/dev/ttyUSB0";
		}

		double wheel_distance;
		if (!private_nh.getParam("wheel_distance", wheel_distance))
		{
			wheel_distance = 0.39;
		}

		kinematic_.init(wheel_distance);

		double wheel_radius;
		if (!private_nh.getParam("wheel_radius", wheel_radius))
		{
			wheel_radius = 0.0762;
		}

		double encoder_resolution;
		if (!private_nh.getParam("encoder_resolution", encoder_resolution))
		{
			encoder_resolution = 36.0;
		}

		std::string driver_version;
		if (!private_nh.getParam("driver_version", driver_version))
		{
			driver_version = "1.1";
		}

		if (!private_nh.getParam("base_tf_frame_id", base_tf_frame_id_))
		{
			base_tf_frame_id_ = "base_link";
		}

		if (!private_nh.getParam("odometry_tf_frame_id", odometry_tf_frame_id_))
		{
			base_tf_frame_id_ = "odom";
		}

		if (!private_nh.getParam("ping_ranger_frame_ids", ping_ranger_frame_ids_))
		{
			ping_ranger_frame_ids_.resize(2);
			ping_ranger_frame_ids_[0] = "ping_ranger1_link";
			ping_ranger_frame_ids_[1] = "ping_ranger2_link";
		}

		if (!private_nh.getParam("ir_ranger_frame_ids", ir_ranger_frame_ids_))
		{
			ir_ranger_frame_ids_.resize(3);
			ir_ranger_frame_ids_[0] = "ir_ranger1_link";
			ir_ranger_frame_ids_[1] = "ir_ranger2_link";
			ir_ranger_frame_ids_[2] = "ir_ranger3_link";
		}

		if (!private_nh.getParam("use_regulated_cmd_vel", use_regulated_cmd_vel_))
		{
			use_regulated_cmd_vel_ = false;
		}

		if (driver_version == "1.1")
		{
			driver_ = new Driver();
		}
		else
		{
			if (driver_version == "1.3")
			{
				driver_ = new Driver1_3();
			}
			else
			{
				ROS_FATAL("The driver version %s is not supported.", driver_version.c_str());
				
				throw Exception();
			}
		}

		try
		{
			driver_->init(port_name.c_str(), wheel_radius, encoder_resolution);
		}
		catch(const ConnectException& except)
		{
			ROS_ERROR("Connecting with the robot failed. Do you have added the current user to the appropirate usergroup (e.g. dialout)?");
		}

		double travelled_lwheel_distance = 0.0;
		double travelled_rwheel_distance = 0.0;

		double odometry_update_interval;

		if (private_nh.getParam("odometry_update_interval", odometry_update_interval))
		{
			odometry_publisher_ = nh.advertise<nav_msgs::Odometry>("odom", 50);

			odometry_update_timer_ = nh.createTimer(ros::Duration(odometry_update_interval), &Controller::odometryUpdateTimerCallback, this);

			try
			{
				driver_->cmdDIST(travelled_lwheel_distance, travelled_rwheel_distance);
			}
			catch(const ErrorResponseException& except)
			{
				ROS_ERROR("Failed to receive the initial travelled wheel distance values for odometry computation from the robot. The robot responded with the error message: %s", except.getErrorMessage());
			}
			catch(const Exception& except)
			{
				ROS_ERROR("Failed to receive the initial travelled wheel distance values for odometry computation from the robot.");
			}
		}

		odometry_.init(wheel_distance, travelled_lwheel_distance, travelled_rwheel_distance);

		double ranger_update_interval;

		if (private_nh.getParam("ranger_update_interval", ranger_update_interval))
		{
			ranger_publisher_ = nh.advertise<sensor_msgs::Range>("ranger", 50);

			ranger_update_timer_ = nh.createTimer(ros::Duration(ranger_update_interval), &Controller::rangerUpdateTimerCallback, this);
		}
	}

	void Controller::odometryUpdateTimerCallback(const ros::TimerEvent& timer_event)
	{
		ROS_ASSERT(driver_ != nullptr);

		try
		{
			double lwheel_distance;
			double rwheel_distance;

			ros::Time current_time = ros::Time::now();

			driver_->cmdDIST(lwheel_distance, rwheel_distance);

			odometry_.update(lwheel_distance, rwheel_distance);

			geometry_msgs::Quaternion odometry_quat = tf::createQuaternionMsgFromYaw(odometry_.getRotation());

			geometry_msgs::TransformStamped odometry_tf_msg;
			odometry_tf_msg.header.stamp = current_time;
			odometry_tf_msg.header.frame_id = odometry_tf_frame_id_;
			odometry_tf_msg.child_frame_id = base_tf_frame_id_;
			odometry_tf_msg.transform.translation.x = odometry_.getTranslationX();
			odometry_tf_msg.transform.translation.y = odometry_.getTranslationY();
			odometry_tf_msg.transform.rotation = odometry_quat;

			odometry_transform_broadcaster_.sendTransform(odometry_tf_msg);

			double lwheel_speed;
			double rwheel_speed;

			driver_->cmdSPD(lwheel_speed, rwheel_speed);

			double translational_base_speed;
			double rotational_base_speed;

			kinematic_.wheelSpeedToBaseSpeed(lwheel_speed, rwheel_speed, translational_base_speed, rotational_base_speed);

			nav_msgs::Odometry odometry_msg;
			odometry_msg.header.stamp = current_time;
			odometry_msg.header.frame_id = odometry_tf_frame_id_;
			odometry_msg.child_frame_id = base_tf_frame_id_;
			odometry_msg.pose.pose.position.x = odometry_.getTranslationX();
			odometry_msg.pose.pose.position.y = odometry_.getTranslationY();
			odometry_msg.pose.pose.orientation = odometry_quat;
			odometry_msg.twist.twist.linear.x = translational_base_speed;
			odometry_msg.twist.twist.angular.z = rotational_base_speed;

			// ToDo: Covariance values.

			odometry_publisher_.publish(odometry_msg);
		}
		catch(const ErrorResponseException& except)
		{
			ROS_ERROR("The publishing of the odometry data failed. An error command response was received: %s", except.getErrorMessage());
		}
		catch(const Exception& except)
		{
			ROS_ERROR("The publishing of the odometry data failed.");
		}
	}

	void Controller::rangerUpdateTimerCallback(const ros::TimerEvent& timer_event)
	{
		ROS_ASSERT(driver_ != nullptr);

		if (ranger_publisher_.getNumSubscribers() > 0)
		{
			if (ping_ranger_frame_ids_.size() > 0)
			{
				try
				{
					std::vector<double> pings = driver_->cmdPING();

					sensor_msgs::Range range_msg;

					range_msg.radiation_type = sensor_msgs::Range::ULTRASOUND;
					range_msg.field_of_view = 0.3f;
					range_msg.min_range = 0.06f;
					range_msg.max_range = 9.56f;

					for (size_t i = 0; i < pings.size() && i < ping_ranger_frame_ids_.size(); i++)
					{
						range_msg.header.frame_id = ping_ranger_frame_ids_[i];
						range_msg.range = static_cast<float>(pings[i]);

						ranger_publisher_.publish(range_msg);
					}
				}
				catch(const ErrorResponseException& except)
				{
					ROS_ERROR("The publishing of the ping ranger data failed. An error command response was received: %s", except.getErrorMessage());
				}
				catch(const Exception& except)
				{
					ROS_ERROR("The publishing of the ping ranger data failed.");
				}
			}

			if (ir_ranger_frame_ids_.size() > 0)
			{
				try
				{
					std::vector<double> values = driver_->cmdADC();

					sensor_msgs::Range range_msg;

					range_msg.radiation_type = sensor_msgs::Range::INFRARED;
					range_msg.field_of_view = 0.3f;
					range_msg.min_range = 0.06f;
					range_msg.max_range = 9.56f;

					for (size_t i = 0; i < values.size() && i < ir_ranger_frame_ids_.size(); i++)
					{
						range_msg.header.frame_id = ir_ranger_frame_ids_[i];
						range_msg.range = static_cast<float>(values[i]);

						ranger_publisher_.publish(range_msg);
					}
				}
				catch(const ErrorResponseException& except)
				{
					ROS_ERROR("The publishing of the infrared ranger data failed. An error command response was received: %s", except.getErrorMessage());
				}
				catch(const Exception& except)
				{
					ROS_ERROR("The publishing of the infrared ranger data failed.");
				}
			}
		}
	}

	void Controller::cmdVELSubscriberCallback(const geometry_msgs::Twist::ConstPtr msg)
	{
		ROS_ASSERT(driver_ != nullptr);

		double lwheel_speed;
		double rwheel_speed;

		kinematic_.baseSpeedToWheelSpeed(msg->linear.x, msg->angular.z, lwheel_speed, rwheel_speed);

		try
		{
			if (use_regulated_cmd_vel_)
			{
				driver_->cmdGOSPD(lwheel_speed, rwheel_speed);
			}
			else
			{
				// ToDo: Conversion from wheel speed values to motor power values.
				driver_->cmdGO(lwheel_speed, rwheel_speed);
			}
		}
		catch(const ErrorResponseException& except)
		{
			ROS_ERROR("cmd_vel failed. The robot responded with an error message: %s", except.getErrorMessage());
		}
		catch(const Exception& except)
		{
			ROS_ERROR("cmd_vel failed.");
		}
	}

	bool Controller::cmdServiceCallback(Cmd::Request& request, Cmd::Response& response)
	{
		ROS_ASSERT(driver_ != nullptr);

		try
		{
			response.response_values = driver_->cmd(request.op_code.c_str(), request.command_parameters.data(), request.command_parameters.size());
		
			return true;
		}
		catch(const CommandOverflowException& except)
		{
			ROS_ERROR("The servie cmd failed due to a command overflow.");
		}
		catch(const ErrorResponseException& except)
		{
			ROS_ERROR("The service cmd failed. The robot responded with the error message: %s", except.getErrorMessage());
		}
		catch(const Exception& except)
		{
			ROS_ERROR("The service cmd failed.");
		}

		return false;
	}

	bool Controller::cmdHWVERServiceCallback(CmdHWVER::Request& request, CmdHWVER::Response& response)
	{
		ROS_ASSERT(driver_ != nullptr);

		try
		{
			response.version = driver_->cmdHWVER();

			return true;
		}
		catch(const ErrorResponseException& except)
		{
			ROS_ERROR("The service cmd_hwver failed. The robot responded with the error message: %s", except.getErrorMessage());
		}
		catch(const Exception& except)
		{
			ROS_ERROR("The service cmd_hwver failed.");
		}

		return false;
	}

	bool Controller::cmdVERServiceCallback(CmdVER::Request& request, CmdVER::Response& response)
	{
		ROS_ASSERT(driver_ != nullptr);

		try
		{
			response.version = driver_->cmdVER();

			return true;
		}
		catch(const ErrorResponseException& except)
		{
			ROS_ERROR("The service cmd_ver failed. The robot responded with the error message: %s", except.getErrorMessage());
		}
		catch(const Exception& except)
		{
			ROS_ERROR("The service cmd_ver failed.");
		}

		return false;
	}

	bool Controller::cmdVERBServiceCallback(CmdVERB::Request& request, CmdVERB::Response& response)
	{
		ROS_ASSERT(driver_ != nullptr);

		try
		{
			driver_->cmdVERB(request.enable);

			return true;
		}
		catch(const ErrorResponseException& except)
		{
			ROS_ERROR("The service cmd_verb failed. The robot responded with the error message: %s", except.getErrorMessage());
		}
		catch(const Exception& except)
		{
			ROS_ERROR("The service cmd_verb failed.");
		}

		return false;
	}

	bool Controller::cmdWATCHServiceCallback(CmdWATCH::Request& request, CmdWATCH::Response& response)
	{
		ROS_ASSERT(driver_ != nullptr);

		try
		{
			driver_->cmdWATCH(request.enable);

			return true;
		}
		catch(const ErrorResponseException& except)
		{
			ROS_ERROR("The service cmd_watch failed. The robot responded with the error message: %s", except.getErrorMessage());
		}
		catch(const Exception& except)
		{
			ROS_ERROR("The service cmd_watch failed.");
		}
	
		return false;
	}

	bool Controller::cmdBLNKServiceCallback(CmdBLNK::Request& request, CmdBLNK::Response& response)
	{
		ROS_ASSERT(driver_ != nullptr);

		try
		{
			driver_->cmdBLNK(request.pin, request.rate);
			return true;
		}
		catch(const ErrorResponseException& except)
		{
			ROS_ERROR("The service cmd_blnk failed. The robot responded with the error message: %s", except.getErrorMessage());
		}
		catch(const Exception& except)
		{
			ROS_ERROR("The service cmd_blnk failed.");
		}

		return false;
	}

	bool Controller::cmdINServiceCallback(CmdIN::Request& request, CmdIN::Response& response)
	{
		ROS_ASSERT(driver_ != nullptr);

		try
		{
			driver_->cmdIN(request.bitmask);

			return true;
		}
		catch(const ErrorResponseException& except)
		{
			ROS_ERROR("The service cmd_in failed. The robot responded with the error message: %s", except.getErrorMessage());
		}
		catch(const Exception& except)
		{
			ROS_ERROR("The service cmd_in failed.");
		}

		return false;
	}

	bool Controller::cmdOUTServiceCallback(CmdOUT::Request& request, CmdOUT::Response& response)
	{
		ROS_ASSERT(driver_ != nullptr);

		try
		{
			driver_->cmdOUT(request.bitmask);

			return true;
		}
		catch(const ErrorResponseException& except)
		{
			ROS_ERROR("The service cmd_out failed. The robot responded with the error message: %s", except.getErrorMessage());
		}
		catch(const Exception& except)
		{
			ROS_ERROR("The service cmd_out failed.");
		}

		return false;
	}

	bool Controller::cmdLOWServiceCallback(CmdLOW::Request& request, CmdLOW::Response& response)
	{
		ROS_ASSERT(driver_ != nullptr);

		try
		{
			driver_->cmdLOW(request.bitmask);

			return true;
		}
		catch(const ErrorResponseException& except)
		{
			ROS_ERROR("The service cmd_low failed. The robot responded with the error message: %s", except.getErrorMessage());
		}
		catch(const Exception& except)
		{
			ROS_ERROR("The service cmd_low failed.");
		}

		return false;
	}

	bool Controller::cmdHIGHServiceCallback(CmdHIGH::Request& request, CmdHIGH::Response& response)
	{
		ROS_ASSERT(driver_ != nullptr);

		try
		{
			driver_->cmdHIGH(request.bitmask);

			return true;
		}
		catch(const ErrorResponseException& except)
		{
			ROS_ERROR("The service cmd_high failed. The robot responded with the error message: %s", except.getErrorMessage());
		}
		catch(const Exception& except)
		{
			ROS_ERROR("The service cmd_high failed.");
		}

		return false;
	}

	bool Controller::cmdINSServiceCallback(CmdINS::Request& request, CmdINS::Response& response)
	{
		ROS_ASSERT(driver_ != nullptr);

		try
		{
			response.bitmask = driver_->cmdINS();

			return true;
		}
		catch(const ErrorResponseException& except)
		{
			ROS_ERROR("The service cmd_ins failed. The robot responded with the error message: %s", except.getErrorMessage());
		}
		catch(const Exception& except)
		{
			ROS_ERROR("The service cmd_ins failed.");
		}

		return false;
	}

	bool Controller::cmdOUTSServiceCallback(CmdOUTS::Request& request, CmdOUTS::Response& response)
	{
		ROS_ASSERT(driver_ != nullptr);

		try
		{
			response.bitmask = driver_->cmdOUTS();
	
			return true;
		}
		catch(const ErrorResponseException& except)
		{
			ROS_ERROR("The service cmd_outs failed. The robot responded with the error message: %s", except.getErrorMessage());
		}
		catch(const Exception& except)
		{
			ROS_ERROR("The service cmd_outs failed.");
		}

		return false;
	}

	bool Controller::cmdLOWSServiceCallback(CmdLOWS::Request& request, CmdLOWS::Response& response)
	{
		ROS_ASSERT(driver_ != nullptr);

		try
		{
			response.bitmask = driver_->cmdLOWS();

			return true;
		}
		catch(const ErrorResponseException& except)
		{
			ROS_ERROR("The service cmd_lows failed. The robot responded with the error message: %s", except.getErrorMessage());
		}
		catch(const Exception& except)
		{
			ROS_ERROR("The service cmd_lows failed.");
		}

		return false;
	}

	bool Controller::cmdHIGHSServiceCallback(CmdHIGHS::Request& request, CmdHIGHS::Response& response)
	{
		ROS_ASSERT(driver_ != nullptr);

		try
		{
			response.bitmask = driver_->cmdHIGHS();

			return true;
		}
		catch(const ErrorResponseException& except)
		{
			ROS_ERROR("The service cmd_highs failed. The robot responded with the error message: %s", except.getErrorMessage());
		}
		catch(const Exception& except)
		{
			ROS_ERROR("The service cmd_highs failed.");
		}

		return false;
	}

	bool Controller::cmdREADServiceCallback(CmdREAD::Request& request, CmdREAD::Response& response)
	{
		ROS_ASSERT(driver_ != nullptr);

		try
		{
			response.bitmask = driver_->cmdREAD();

			return true;
		}
		catch(const ErrorResponseException& except)
		{
			ROS_ERROR("The service cmd_read failed. The robot responded with the error message: %s", except.getErrorMessage());
		}
		catch(const Exception& except)
		{
			ROS_ERROR("The service cmd_read failed.");
		}

		return false;
	}

	bool Controller::cmdSPNGServiceCallback(CmdSPNG::Request& request, CmdSPNG::Response& response)
	{
		ROS_ASSERT(driver_ != nullptr);

		try
		{
			driver_->cmdSPNG(request.bitmask);

			return true;
		}
		catch(const ErrorResponseException& except)
		{
			ROS_ERROR("The service cmd_spng failed. The robot responded with the error message: %s", except.getErrorMessage());
		}
		catch(const Exception& except)
		{
			ROS_ERROR("The service cmd_spng failed.");
		}

		return false;
	}

	bool Controller::cmdSGPServiceCallback(CmdSGP::Request& request, CmdSGP::Response& response)
	{
		ROS_ASSERT(driver_ != nullptr);

		try
		{
			driver_->cmdSGP(request.bitmask);

			return true;
		}
		catch(const ErrorResponseException& except)
		{
			ROS_ERROR("The service cmd_sgp failed. The robot responded with the error message: %s", except.getErrorMessage());
		}
		catch(const Exception& except)
		{
			ROS_ERROR("The service cmd_spg failed.");
		}

		return false;
	}

	bool Controller::cmdPINGServiceCallback(CmdPING::Request& request, CmdPING::Response& response)
	{
		ROS_ASSERT(driver_ != nullptr);

		try
		{
			response.pings = driver_->cmdPING();

			return true;
		}
		catch(const ErrorResponseException& except)
		{
			ROS_ERROR("The service cmd_ping failed. The robot responded with the error message: %s", except.getErrorMessage());
		}
		catch(const Exception& except)
		{
			ROS_ERROR("The service cmd_ping failed.");
		}

		return false;
	}

	bool Controller::cmdADCServiceCallback(CmdADC::Request& request, CmdADC::Response& response)
	{
		ROS_ASSERT(driver_ != nullptr);

		try
		{
			response.values = driver_->cmdADC();

			return true;
		}
		catch(const ErrorResponseException& except)
		{
			ROS_ERROR("The service cmd_adc failed. The robot responded with the error message: %s", except.getErrorMessage());
		}
		catch(const Exception& except)
		{
			ROS_ERROR("The service cmd_adc failed.");
		}

		return false;
	}

	bool Controller::cmdGOServiceCallback(CmdGO::Request& request, CmdGO::Response& response)
	{
		ROS_ASSERT(driver_ != nullptr);

		try
		{
			driver_->cmdGO(request.lwheel_power, request.rwheel_power);
		
			return true;
		}
		catch(const ErrorResponseException& except)
		{
			ROS_ERROR("The service cmd_go failed. The robot responded with the error message: %s", except.getErrorMessage());
		}
		catch(const Exception& except)
		{
			ROS_ERROR("The service cmd_go failed.");
		}

		return false;
	}

	bool Controller::cmdGOSPDServiceCallback(CmdGOSPD::Request& request, CmdGOSPD::Response& response)
	{
		ROS_ASSERT(driver_ != nullptr);

		try
		{
			driver_->cmdGOSPD(request.lwheel_speed, request.rwheel_speed);

			return true;
		}
		catch(const ErrorResponseException& except)
		{
			ROS_ERROR("The service cmd_gospd failed. The robot responded with the error message: %s", except.getErrorMessage());
		}
		catch(const Exception& except)
		{
			ROS_ERROR("The service cmd_gospd failed.");
		}

		return false;
	}

	bool Controller::cmdSTOPServiceCallback(CmdSTOP::Request& request, CmdSTOP::Response& response)
	{
		ROS_ASSERT(driver_ != nullptr);

		try
		{
			driver_->cmdSTOP(request.distance);

			return true;
		}
		catch(const ErrorResponseException& except)
		{
			ROS_ERROR("The service cmd_stop failed. The robot responded with the error message: %s", except.getErrorMessage());
		}
		catch(const Exception& except)
		{
			ROS_ERROR("The service cmd_stop failed.");
		}

		return false;
	}

	bool Controller::cmdTRVLServiceCallback(CmdTRVL::Request& request, CmdTRVL::Response& response)
	{
		ROS_ASSERT(driver_ != nullptr);

		try
		{
			driver_->cmdTRVL(request.distance, request.speed);

			return true;
		}
		catch(const ErrorResponseException& except)
		{
			ROS_ERROR("The service cmd_trvl failed. The robot responded with the error message: %s", except.getErrorMessage());
		}
		catch(const Exception& except)
		{
			ROS_ERROR("The service cmd_trvl failed.");
		}

		return false;
	}

	bool Controller::cmdTURNServiceCallback(CmdTURN::Request& request, CmdTURN::Response& response)
	{
		ROS_ASSERT(driver_ != nullptr);

		try
		{
			driver_->cmdTURN(request.angle, request.speed);
	
			return true;
		}
		catch(const ErrorResponseException& except)
		{
			ROS_ERROR("The service cmd_turn failed. The robot responded with the error message: %s", except.getErrorMessage());
		}
		catch(const Exception& except)
		{
			ROS_ERROR("The service cmd_turn failed.");
		}

		return false;
	}

	bool Controller::cmdACCServiceCallback(CmdACC::Request& request, CmdACC::Response& response)
	{
		ROS_ASSERT(driver_ != nullptr);

		try
		{
			driver_->cmdACC(request.rate);

			return true;
		}
		catch(const ErrorResponseException& except)
		{
			ROS_ERROR("The service cmd_acc failed. The robot responded with the error message: %s", except.getErrorMessage());
		}
		catch(const Exception& except)
		{
			ROS_ERROR("The service cmd_acc failed.");
		}

		return false;
	}

	bool Controller::cmdSPDServiceCallback(CmdSPD::Request& request, CmdSPD::Response& response)
	{
		ROS_ASSERT(driver_ != nullptr);

		try
		{
			driver_->cmdSPD(response.lwheel_speed, response.rwheel_speed);

			return true;
		}
		catch(const ErrorResponseException& except)
		{
			ROS_ERROR("The service cmd_spd failed. The robot responded with the error message: %s", except.getErrorMessage());
		}
		catch(const Exception& except)
		{
			ROS_ERROR("The service cmd_spd failed.");
		}

		return false;
	}

	bool Controller::cmdHEADServiceCallback(CmdHEAD::Request& request, CmdHEAD::Response& response)
	{
		ROS_ASSERT(driver_ != nullptr);

		try
		{
			response.heading = driver_->cmdHEAD();

			return true;
		}
		catch(const ErrorResponseException& except)
		{
			ROS_ERROR("The service cmd_head failed. The robot responded with the error message: %s", except.getErrorMessage());
		}
		catch(const Exception& except)
		{
			ROS_ERROR("The service cmd_head failed.");
		}

		return false;
	}

	bool Controller::cmdDISTServiceCallback(CmdDIST::Request& request, CmdDIST::Response& response)
	{
		ROS_ASSERT(driver_ != nullptr);

		try
		{
			driver_->cmdDIST(response.lwheel_distance, response.rwheel_distance);

			return true;
		}
		catch(const ErrorResponseException& except)
		{
			ROS_ERROR("The service cmd_dist failed. The robot responded with the error message: %s", except.getErrorMessage());
		}
		catch(const Exception& except)
		{
			ROS_ERROR("The service cmd_dist failed.");
		}

		return false;
	}

	bool Controller::cmdRSTServiceCallback(CmdRST::Request& request, CmdRST::Response& response)
	{
		ROS_ASSERT(driver_ != nullptr);

		try
		{
			driver_->cmdRST();

			return true;
		}
		catch(const ErrorResponseException& except)
		{
			ROS_ERROR("The service cmd_rst failed. The robot responded with the error message: %s", except.getErrorMessage());
		}
		catch(const Exception& except)
		{
			ROS_ERROR("The service cmd_rst failed.");
		}

		return false;
	}

} // namespace eddie_controller
