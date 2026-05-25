#ifndef EDDIE_CONTROLLER_DRIVER_H
#define EDDIE_CONTROLLER_DRIVER_H

#include <cstddef>
#include <cstdint>
#include <vector>

#include "serial_port.h"

namespace eddie_controller
{

	class Driver
	{
	public:
		virtual ~Driver()
		{

		}

		virtual void init(const char* port_name, double wheel_radius, double encoder_resolution);

		virtual std::vector<uint32_t> cmd(const char* op_code, const uint32_t* command_parameters, size_t num_command_parameters);

		virtual uint32_t cmdHWVER();

		virtual uint32_t cmdVER();

		virtual void cmdVERB(bool mode);

		virtual void cmdWATCH(bool mode);

		virtual void cmdBLNK(uint32_t pin, double rate);

		virtual void cmdIN(uint32_t bitmask);

		virtual void cmdOUT(uint32_t bitmask);

		virtual void cmdLOW(uint32_t bitmask);

		virtual void cmdHIGH(uint32_t bitmask);

		virtual uint32_t cmdINS();

		virtual uint32_t cmdOUTS();

		virtual uint32_t cmdLOWS();

		virtual uint32_t cmdHIGHS();

		virtual uint32_t cmdREAD();

		virtual void cmdSPNG(uint32_t bitmask);

		virtual void cmdSGP(uint32_t bitmask);

		virtual std::vector<double> cmdPING();

		virtual std::vector<double> cmdADC();

		virtual void cmdGO(double lwheel_power, double rwheel_power);

		virtual void cmdGOSPD(double lwheel_speed, double rwheel_speed);

		virtual void cmdSTOP(double distance);

		virtual void cmdSTOP();

		virtual void cmdTRVL(double distance, double speed);

		virtual void cmdTURN(double angle, double wheel_speed);

		virtual void cmdACC(double rate);

		virtual void cmdSPD(double& lwheel_speed, double& rwheel_speed);

		virtual double cmdHEAD();

		virtual void cmdDIST(double& lwheel_speed, double& rwheel_speed);

		virtual void cmdRST();

	protected:
		SerialPort serial_port_;

		double wheel_radius_;

		double encoder_resolution_;


		void clamp(double& value, double min, double max) const;

		double metersToEncoderSteps(double value) const;

		double radiansToDegrees(double values) const;

		double encoderStepsToMeters(double value) const;

		double degreesToRadians(double value) const;
	};

} // namespace eddie_controller

#endif // EDDIE_CONTROLLER_DRIVER_H
