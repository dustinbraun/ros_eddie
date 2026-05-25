#include <cmath>

#include "driver1_3.h"
#include "exceptions.h"

namespace eddie_controller
{

    void Driver1_3::cmdWATCH(bool mode)
    {
        uint32_t command_parameter = static_cast<uint32_t>(mode);

		std::vector<uint32_t> response_values = cmd("WATCH", &command_parameter, 1);

		if (response_values.size() != 0)
		{
			// Expecting no response values.
			throw ResponseFormatException();
		}
    }

    void Driver1_3::cmdTRVL(double distance, double speed)
    {
        distance = round(metersToEncoderSteps(distance));
		clamp(distance, -32768.0, 32767.0);

		// Difference to driver version 1.1: speed max. 255 instead of 127.
		speed = round(metersToEncoderSteps(speed));
		clamp(speed, 1.0, 255.0);

		uint32_t command_parameters[2];
		command_parameters[0] = static_cast<uint32_t>(static_cast<uint16_t>(static_cast<int16_t>(distance)));
		command_parameters[1] = static_cast<uint32_t>(speed);

		std::vector<uint32_t> response_values = cmd("TRVL", command_parameters, 2);

		if (response_values.size() != 0)
		{
			// Expecting no response values.
			throw ResponseFormatException();
		}
    }

    void Driver1_3::cmdTURN(double angle, double wheel_speed)
    {
        angle = round(radiansToDegrees(angle));
		clamp(angle, -32768.0, 32767.0);

		// Difference to driver version 1.1: wheel_speed max. 255 instead of 127.
		wheel_speed = round(metersToEncoderSteps(wheel_speed));
		clamp(wheel_speed, 1.0, 255.0);

		uint32_t command_parameters[2];
		command_parameters[0] = static_cast<uint32_t>(static_cast<uint16_t>(static_cast<int16_t>(angle)));
		command_parameters[1] = static_cast<uint32_t>(wheel_speed);

		std::vector<uint32_t> response_values = cmd("TURN", command_parameters, 2);

		if (response_values.size() != 0)
		{
			// Expecting no response values.
			throw ResponseFormatException();
		}
    }

    void Driver1_3::cmdACC(double rate)
    {
		// Difference to driver version 1.1: rate max. 2047 instead of 255.
        rate = round(metersToEncoderSteps(rate));
		clamp(rate, 1.0, 2047.0);
		
		uint32_t command_parameter = static_cast<uint32_t>(rate);

		std::vector<uint32_t> response_values = cmd("ACC", &command_parameter, 1);

		if (response_values.size() != 0)
		{
			// Expecting no response values.
			throw ResponseFormatException();
		}
    }

} // namespace eddie_controller