#ifndef EDDIE_KEYOP_KEYOP_H
#define EDDIE_KEYOP_KEYOP_H

#include <ros/ros.h>

namespace eddie_keyop
{

	class Keyop
	{
	public:
		Keyop();

		void init(ros::NodeHandle& nh, ros::NodeHandle& private_nh);

		void onWDown();
		void onSDown();
		void onADown();
		void onDDown();

		void onWUp();
		void onSUp();
		void onAUp();
		void onDUp();

		void updateVel();

		void update();

		void publish();

	private:
		double max_translational_vel_;
		double max_rotational_vel_;
		double repub_period_;

		double translational_vel_;
		double rotational_vel_;

		bool w_down_;
		bool s_down_;
		bool a_down_;
		bool d_down_;

		ros::Publisher cmd_vel_publisher_;

		ros::Time last_pub_;
	};

} // namespace eddie_keyop

#endif // EDDIE_KEYOP_KEYOP_H