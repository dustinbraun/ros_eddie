#ifndef EDDIE_CONTROLLER_KINEMATIC_H
#define EDDIE_CONTROLLER_KINEMATIC_H

namespace eddie_controller
{
	class Kinematic
	{
	public:
		void init(double wheel_distance)
		{
			wheel_distance_ = wheel_distance;
		}

		void baseSpeedToWheelSpeed(double translational_base_speed, double rotational_base_speed, double& lwheel_speed, double& rwheel_speed) const
		{
			lwheel_speed = translational_base_speed - rotational_base_speed*wheel_distance_*0.5;
			rwheel_speed = translational_base_speed + rotational_base_speed*wheel_distance_*0.5;
		}

		void wheelSpeedToBaseSpeed(double lwheel_speed, double rwheel_speed, double& translational_base_speed, double& rotational_base_speed) const
		{
			translational_base_speed = (rwheel_speed + lwheel_speed)*0.5;

			rotational_base_speed = (rwheel_speed - lwheel_speed)/wheel_distance_;
		}

	private:
		double wheel_distance_;
	};

} // namespace eddie_controller

#endif // EDDIE_CONTROLLER_KINEMATIC_H
