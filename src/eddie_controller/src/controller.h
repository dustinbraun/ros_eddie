#ifndef EDDIE_CONTROLLER_CONTROLLER_H
#define EDDIE_CONTROLLER_CONTROLLER_H

#include <string>
#include <vector>
#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <sensor_msgs/Range.h>
#include <nav_msgs/Odometry.h>
#include <tf/transform_broadcaster.h>

#include "eddie_controller/Cmd.h"
#include "eddie_controller/CmdHWVER.h"
#include "eddie_controller/CmdVER.h"
#include "eddie_controller/CmdVERB.h"
#include "eddie_controller/CmdWATCH.h"
#include "eddie_controller/CmdBLNK.h"
#include "eddie_controller/CmdIN.h"
#include "eddie_controller/CmdOUT.h"
#include "eddie_controller/CmdLOW.h"
#include "eddie_controller/CmdHIGH.h"
#include "eddie_controller/CmdINS.h"
#include "eddie_controller/CmdOUTS.h"
#include "eddie_controller/CmdLOWS.h"
#include "eddie_controller/CmdHIGHS.h"
#include "eddie_controller/CmdREAD.h"
#include "eddie_controller/CmdSPNG.h"
#include "eddie_controller/CmdSGP.h"
#include "eddie_controller/CmdPING.h"
#include "eddie_controller/CmdADC.h"
#include "eddie_controller/CmdGO.h"
#include "eddie_controller/CmdGOSPD.h"
#include "eddie_controller/CmdSTOP.h"
#include "eddie_controller/CmdTRVL.h"
#include "eddie_controller/CmdTURN.h"
#include "eddie_controller/CmdACC.h"
#include "eddie_controller/CmdSPD.h"
#include "eddie_controller/CmdHEAD.h"
#include "eddie_controller/CmdDIST.h"
#include "eddie_controller/CmdRST.h"

#include "driver.h"
#include "kinematic.h"
#include "odometry.h"

namespace eddie_controller
{

	class Controller
	{
	public:
		Controller();

		~Controller();

		void init(ros::NodeHandle& nh, ros::NodeHandle& private_nh);

		void odometryUpdateTimerCallback(const ros::TimerEvent& timer_event);

		void rangerUpdateTimerCallback(const ros::TimerEvent& timer_event);

		void cmdVELSubscriberCallback(const geometry_msgs::Twist::ConstPtr msg);

		bool cmdServiceCallback(Cmd::Request& request, Cmd::Response& response);

		bool cmdHWVERServiceCallback(CmdHWVER::Request& request, CmdHWVER::Response& response);

		bool cmdVERServiceCallback(CmdVER::Request& request, CmdVER::Response& response);

		bool cmdVERBServiceCallback(CmdVERB::Request& request, CmdVERB::Response& response);

		bool cmdWATCHServiceCallback(CmdWATCH::Request& request, CmdWATCH::Response& response);

		bool cmdBLNKServiceCallback(CmdBLNK::Request& request, CmdBLNK::Response& response);

		bool cmdINServiceCallback(CmdIN::Request& request, CmdIN::Response& response);

		bool cmdOUTServiceCallback(CmdOUT::Request& request, CmdOUT::Response& response);

		bool cmdLOWServiceCallback(CmdLOW::Request& request, CmdLOW::Response& response);

		bool cmdHIGHServiceCallback(CmdHIGH::Request& request, CmdHIGH::Response& response);

		bool cmdINSServiceCallback(CmdINS::Request& request, CmdINS::Response& response);

		bool cmdOUTSServiceCallback(CmdOUTS::Request& request, CmdOUTS::Response& response);

		bool cmdLOWSServiceCallback(CmdLOWS::Request& request, CmdLOWS::Response& response);

		bool cmdHIGHSServiceCallback(CmdHIGHS::Request& request, CmdHIGHS::Response& response);

		bool cmdREADServiceCallback(CmdREAD::Request& request, CmdREAD::Response& response);

		bool cmdSPNGServiceCallback(CmdSPNG::Request& request, CmdSPNG::Response& response);

		bool cmdSGPServiceCallback(CmdSGP::Request& request, CmdSGP::Response& response);

		bool cmdPINGServiceCallback(CmdPING::Request& request, CmdPING::Response& response);

		bool cmdADCServiceCallback(CmdADC::Request& request, CmdADC::Response& response);

		bool cmdGOServiceCallback(CmdGO::Request& request, CmdGO::Response& response);

		bool cmdGOSPDServiceCallback(CmdGOSPD::Request& request, CmdGOSPD::Response& response);

		bool cmdSTOPServiceCallback(CmdSTOP::Request& request, CmdSTOP::Response& response);

		bool cmdTRVLServiceCallback(CmdTRVL::Request& request, CmdTRVL::Response& response);

		bool cmdTURNServiceCallback(CmdTURN::Request& request, CmdTURN::Response& response);

		bool cmdACCServiceCallback(CmdACC::Request& request, CmdACC::Response& response);

		bool cmdSPDServiceCallback(CmdSPD::Request& request, CmdSPD::Response& response);

		bool cmdHEADServiceCallback(CmdHEAD::Request& request, CmdHEAD::Response& response);

		bool cmdDISTServiceCallback(CmdDIST::Request& request, CmdDIST::Response& response);

		bool cmdRSTServiceCallback(CmdRST::Request& request, CmdRST::Response& response);

	private:
		Driver* driver_;

		Odometry odometry_;

		Kinematic kinematic_;

		ros::Subscriber cmd_vel_subscriber_;

		ros::Publisher odometry_publisher_;

		ros::Publisher ranger_publisher_;

		ros::Timer odometry_update_timer_;

		ros::Timer ranger_update_timer_;

		ros::ServiceServer cmd_service_;

		ros::ServiceServer cmd_hwver_service_;

		ros::ServiceServer cmd_ver_service_;

		ros::ServiceServer cmd_verb_service_;

		ros::ServiceServer cmd_watch_service_;

		ros::ServiceServer cmd_blnk_service_;

		ros::ServiceServer cmd_in_service_;

		ros::ServiceServer cmd_out_service_;

		ros::ServiceServer cmd_low_service_;

		ros::ServiceServer cmd_high_service_;

		ros::ServiceServer cmd_ins_service_;

		ros::ServiceServer cmd_outs_service_;

		ros::ServiceServer cmd_lows_service_;

		ros::ServiceServer cmd_highs_service_;

		ros::ServiceServer cmd_read_service_;

		ros::ServiceServer cmd_spng_service_;

		ros::ServiceServer cmd_sgp_service_;

		ros::ServiceServer cmd_ping_service_;

		ros::ServiceServer cmd_adc_service_;

		ros::ServiceServer cmd_go_service_;

		ros::ServiceServer cmd_gospd_service_;

		ros::ServiceServer cmd_stop_service_;

		ros::ServiceServer cmd_trvl_service_;

		ros::ServiceServer cmd_turn_service_;

		ros::ServiceServer cmd_acc_service_;

		ros::ServiceServer cmd_spd_service_;

		ros::ServiceServer cmd_head_service_;

		ros::ServiceServer cmd_dist_service_;

		ros::ServiceServer cmd_rst_service_;

		tf::TransformBroadcaster odometry_transform_broadcaster_;

		bool use_regulated_cmd_vel_;

		std::vector<std::string> ping_ranger_frame_ids_;

		std::vector<std::string> ir_ranger_frame_ids_;

		std::string base_tf_frame_id_;

		std::string odometry_tf_frame_id_;
	};

} // namespace eddie_controller

#endif // EDDIE_CONTROLLER_CONTROLLER_H
