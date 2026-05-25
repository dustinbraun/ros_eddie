#include <cassert>
#include <cmath>
#include <string>

#include "driver.h"
#include "exceptions.h"

namespace eddie_controller
{

	namespace
	{

		const double g_pi2 = 6.28318530718;

		class CommandEncoder
		{
		public:
			// Returns the capacity of the buffer.
			size_t getCapacity() const
			{
				return 254;
			}

			// Encodes the command with optional parameters. Returns the number of encoded bytes including the terminating '\r'.
			size_t encode(const char* op_code, const uint32_t* parameters, size_t num_parameters)
			{
				pos_ = 0;
			
				putOpCode(op_code);

				if (parameters != nullptr)
				{
					for (size_t i = 0; i < num_parameters; i++)
					{
						putSpace();
						putParameter(parameters[i]);
					}
				}

				putTerminator();

				return pos_;
			}

			const char* getBuffer() const
			{
				return buffer_;
			}

		private:
			char buffer_[254];

			size_t pos_;


			void putChar(char c)
			{
				if (pos_ >= getCapacity())
				{
					throw CommandOverflowException();
				}

				buffer_[pos_] = c;

				pos_++;
			}

			void putOpCode(const char* op_code)
			{
				assert(op_code != nullptr);

				while (*op_code != '\0')
				{
					putChar(*op_code);

					op_code++;
				}
			}

			void putSpace()
			{
				putChar(' ');
			}

			void putTerminator()
			{
				putChar('\r');
			}

			void putParameter(uint32_t value)
			{
				size_t pos = pos_;

				for (int i = 7; i >= 0; i--)
				{
					size_t put_count = pos_ - pos;

					uint32_t nib = (value>>(i*4))&0xF;

					// Ignore leading zeros.
					if (put_count != 0 || nib != 0x0)
					{
						char hex;

						switch(nib)
						{
						case 0x0: hex = '0'; break;
						case 0x1: hex = '1'; break;
						case 0x2: hex = '2'; break;
						case 0x3: hex = '3'; break;
						case 0x4: hex = '4'; break;
						case 0x5: hex = '5'; break;
						case 0x6: hex = '6'; break;
						case 0x7: hex = '7'; break;
						case 0x8: hex = '8'; break;
						case 0x9: hex = '9'; break;
						case 0xA: hex = 'A'; break;
						case 0xB: hex = 'B'; break;
						case 0xC: hex = 'C'; break;
						case 0xD: hex = 'D'; break;
						case 0xE: hex = 'E'; break;
						case 0xF: hex = 'F'; break;
						}

						putChar(hex);
					}
				}

				size_t put_count = pos_ - pos;

				if (put_count == 0)
				{
					putChar('0');
				}
			}
		};

		class ResponseDecoder
		{
		public:
			// Returns the capacity of the buffer.
			size_t getCapacity() const
			{
				return 254;
			}

			// Decodes the encoded data in the buffer and returns the decodes response values.
			std::vector<uint32_t> decode()
			{
				if (isError())
				{
					throw ErrorResponseException(std::string(getBuffer(), getSize()));
				}

				pos_ = 0;

				std::vector<uint32_t> response_values;

				for (;;)
				{
					popSpaces();
		
					if (isTerminator())
					{
						return response_values;
					}

					uint32_t response_value;

					size_t pos = pos_;

					popValue(response_value);

					size_t pop_count = pos_ - pos;

					if (pop_count == 0)
					{
						// Expecting a hex value here.
						throw ResponseFormatException();
					}

					if (pop_count > 8)
					{
						// Expecting a 32 bit response value.
						throw ResponseValueException();
					}

					if (response_values.size() == 0)
					{
						response_values.reserve(16);
					}

					response_values.push_back(response_value);
				}
			}

			const char* getBuffer() const
			{
				return buffer_;
			}

			// Can be used to fill the buffer with encoded data. The encoded data must end with '\r'.
			char* getBuffer()
			{
				return buffer_;
			}

		private:
			char buffer_[254];

			size_t pos_;


			char getChar() const
			{
				if (pos_ >= getCapacity())
				{
					// Buffer overflow.
					throw ResponseOverflowException();
				}

				return buffer_[pos_];
			}

			char getChar(size_t pos) const
			{
				if (pos >= getCapacity())
				{
					// Buffer overflow.
					throw ResponseOverflowException();
				}

				return buffer_[pos];
			}

			void popChar()
			{
				pos_++;
			}

			// Returns the size of the encoded data in buffer_ without the terminating '\r'.
			size_t getSize() const
			{
				size_t i = 0;
				
				while (getChar(i) != '\r')
				{
					i++;
				}

				return i;
			}

			bool isTerminator() const
			{
				return getChar() == '\r';
			}

			// Checks if the encoded data in buffer_ is a error response message from robot.
			bool isError() const
			{
				return buffer_[0] == 'E' && buffer_[1] == 'R' && buffer_[2] == 'R' && buffer_[3] == 'O' && buffer_[4] == 'R';
			}

			void popSpaces()
			{
				while (getChar() == ' ' || getChar() == '\t')
				{
					popChar();
				}
			}

			// Pops a hexadecimal encoded value from buffer_.
			void popValue(uint32_t& value)
			{
				value = 0;

				for (;;)
				{
					uint32_t nib;

					switch (getChar())
					{
					case '0': nib = 0x0; break;
					case '1': nib = 0x1; break;
					case '2': nib = 0x2; break;
					case '3': nib = 0x3; break;
					case '4': nib = 0x4; break;
					case '5': nib = 0x5; break;
					case '6': nib = 0x6; break;
					case '7': nib = 0x7; break;
					case '8': nib = 0x8; break;
					case '9': nib = 0x9; break;
					case 'A': nib = 0xA; break;
					case 'B': nib = 0xB; break;
					case 'C': nib = 0xC; break;
					case 'D': nib = 0xD; break;
					case 'E': nib = 0xE; break;
					case 'F': nib = 0xF; break;
					default:
						return;
					}

					value = (value<<4)|nib;

					popChar();
				}
			}
		};
		
	} // namespace

	void Driver::init(const char* port_name, double wheel_radius, double encoder_resolution)
	{
		wheel_radius_ = wheel_radius;

		encoder_resolution_ = encoder_resolution;
		
		serial_port_.init(port_name);
	}

	// Encodes and sends the command to the robot and decodes and returns the response.
	// op_code: OP code of the command as NULL terminated string.
	// command_parameters: Pointer to an array of command parameters to encode and send.
	// num_command_parameters: The number of command parameters in the array.
	// Returns the received and decoded response values.
	std::vector<uint32_t> Driver::cmd(const char* op_code, const uint32_t* command_parameters, size_t num_command_parameters)
	{
		CommandEncoder command_encoder;

		size_t command_size = command_encoder.encode(op_code, command_parameters, num_command_parameters);

		ResponseDecoder response_decoder;

		serial_port_.exchange(command_encoder.getBuffer(), command_size, response_decoder.getBuffer(), response_decoder.getCapacity());

		return response_decoder.decode();
	}

	uint32_t Driver::cmdHWVER()
	{
		std::vector<uint32_t> response_values = cmd("HWVER", nullptr, 0);

		if (response_values.size() != 1)
		{
			// Expecting 1 response value.
			throw ResponseFormatException();
		}

		return response_values[0];
	}

	uint32_t Driver::cmdVER()
	{
		std::vector<uint32_t> response_values = cmd("VER", nullptr, 0);

		if (response_values.size() != 1)
		{
			// Expecting 1 response value.
			throw ResponseFormatException();
		}

		return response_values[0];
	}

	void Driver::cmdVERB(bool mode)
	{
		uint32_t command_parameter = static_cast<uint32_t>(mode);

		std::vector<uint32_t> response_values = cmd("VERB", &command_parameter, 1);

		if (response_values.size() != 0)
		{
			// Expecting no response values.
			throw ResponseFormatException();
		}
	}

	void Driver::cmdWATCH(bool mode)
	{
		// The command WATCH is not supported in firmware version 1.1.
		throw CommandException();
	}

	void Driver::cmdBLNK(uint32_t pin, double rate)
	{
		rate = round(rate*10.0);
		clamp(rate, 0.0, 65535.0);

		uint32_t command_parameters[2];
		command_parameters[0] = pin;
		command_parameters[1] = static_cast<uint32_t>(rate);

		std::vector<uint32_t> response_values = cmd("BLNK", command_parameters, 2);

		if (response_values.size() != 0)
		{
			// Expecting no response values.
			throw ResponseFormatException();
		}
	}

	void Driver::cmdIN(uint32_t bitmask)
	{
		std::vector<uint32_t> response_values = cmd("IN", &bitmask, 1);

		if (response_values.size() != 0)
		{
			// Expecting no response values.
			throw ResponseFormatException();
		}
	}

	void Driver::cmdOUT(uint32_t bitmask)
	{
		std::vector<uint32_t> response_values = cmd("OUT", &bitmask, 1);

		if (response_values.size() != 0)
		{
			// Expecting no response values.
			throw ResponseFormatException();
		}
	}

	void Driver::cmdLOW(uint32_t bitmask)
	{
		std::vector<uint32_t> response_values = cmd("LOW", &bitmask, 1);

		if (response_values.size() != 0)
		{
			// Expecting no response values.
			throw ResponseFormatException();
		}
	}

	void Driver::cmdHIGH(uint32_t bitmask)
	{
		std::vector<uint32_t> response_values = cmd("HIGH", &bitmask, 1);

		if (response_values.size() != 0)
		{
			// Expecting no response values.
			throw ResponseFormatException();
		}
	}

	uint32_t Driver::cmdINS()
	{
		std::vector<uint32_t> response_values = cmd("INS", nullptr, 0);

		if (response_values.size() != 1)
		{
			// Expecting 1 response value.
			throw ResponseFormatException();
		}

		return response_values[0];
	}

	uint32_t Driver::cmdOUTS()
	{
		std::vector<uint32_t> response_values = cmd("OUTS", nullptr, 0);

		if (response_values.size() != 1)
		{
			// Expecting 1 response value.
			throw ResponseFormatException();
		}

		return response_values[0];
	}

	uint32_t Driver::cmdLOWS()
	{
		std::vector<uint32_t> response_values = cmd("LOWS", nullptr, 0);

		if (response_values.size() != 1)
		{
			// Expecting 1 response value.
			throw ResponseFormatException();
		}

		return response_values[0];
	}

	uint32_t Driver::cmdHIGHS()
	{
		std::vector<uint32_t> response_values = cmd("HIGHS", nullptr, 0);

		if (response_values.size() != 1)
		{
			// Expecting 1 response value.
			throw ResponseFormatException();
		}

		return response_values[0];
	}

	uint32_t Driver::cmdREAD()
	{
		std::vector<uint32_t> response_values = cmd("READ", nullptr, 0);

		if (response_values.size() != 1)
		{
			// Expecting 1 response value.
			throw ResponseFormatException();
		}

		return response_values[0];
	}

	void Driver::cmdSPNG(uint32_t bitmask)
	{
		std::vector<uint32_t> response_values = cmd("SPNG", &bitmask, 1);

		if (response_values.size() != 0)
		{
			// Expecting no response values.
			throw ResponseFormatException();
		}
	}

	void Driver::cmdSGP(uint32_t bitmask)
	{
		std::vector<uint32_t> response_values = cmd("SGP", &bitmask, 1);

		if (response_values.size() != 0)
		{
			// Expecting no response values.
			throw ResponseFormatException();
		}
	}

	// Returns the ping distances in meters.
	std::vector<double> Driver::cmdPING()
	{
		std::vector<uint32_t> response_values = cmd("PING", nullptr, 0);

		std::vector<double> pings(response_values.size());

		for (size_t i = 0; i < response_values.size(); i++)
		{
			pings[i] = static_cast<double>(response_values[i])/470.2;
		}

		return pings;
	}

	// Returns the ADC measurements in volt.
	std::vector<double> Driver::cmdADC()
	{
		std::vector<uint32_t> response_values = cmd("ADC", nullptr, 0);

		std::vector<double> values(response_values.size());

		for (size_t i = 0; i < response_values.size(); i++)
		{
			values[i] = static_cast<double>(response_values[i])*5.0/4095.0;
		}

		return values;
	}

	// lwheel_power and rwheel_power max. forward: 1.0, max. backward: -1.0.
	void Driver::cmdGO(double lwheel_power, double rwheel_power)
	{
		lwheel_power = round(lwheel_power*127.0);
		clamp(lwheel_power, -1.0, 1.0);

		rwheel_power = round(rwheel_power*127.0);
		clamp(rwheel_power, -1.0, 1.0);
		
		uint32_t command_parameters[2];
		command_parameters[0] = static_cast<uint32_t>(static_cast<uint8_t>(static_cast<int8_t>(lwheel_power)));
		command_parameters[1] = static_cast<uint32_t>(static_cast<uint8_t>(static_cast<int8_t>(rwheel_power)));

		std::vector<uint32_t> response_values = cmd("GO", command_parameters, 2);

		if (response_values.size() != 0)
		{
			// Expecting no response values.
			throw ResponseFormatException();
		}
	}

	// lwheel_speed and rwheel_speed in meters per second.
	void Driver::cmdGOSPD(double lwheel_speed, double rwheel_speed)
	{
		lwheel_speed = round(metersToEncoderSteps(lwheel_speed));
		clamp(lwheel_speed, -32768.0, 32767.0);

		rwheel_speed = round(metersToEncoderSteps(rwheel_speed));
		clamp(rwheel_speed, -32768.0, 32767.0);

		uint32_t command_parameters[2];
		command_parameters[0] = static_cast<uint32_t>(static_cast<uint16_t>(static_cast<int16_t>(lwheel_speed)));
		command_parameters[1] = static_cast<uint32_t>(static_cast<uint16_t>(static_cast<int16_t>(rwheel_speed)));

		std::vector<uint32_t> response_values = cmd("GOSPD", command_parameters, 2);

		if (response_values.size() != 0)
		{
			// Expecting no response values.
			throw ResponseFormatException();
		}
	}

	// distance in meters.
	void Driver::cmdSTOP(double distance)
	{
		distance = round(metersToEncoderSteps(distance));
		clamp(distance, 0.0, 65535.0);

		uint32_t command_parameter = static_cast<uint32_t>(distance);

		std::vector<uint32_t> response_values = cmd("STOP", &command_parameter, 1);

		if (response_values.size() != 0)
		{
			// Expecting no response values.
			throw ResponseFormatException();
		}
	}

	void Driver::cmdSTOP()
	{
		uint32_t command_parameter = 0;

		std::vector<uint32_t> response_values = cmd("STOP", &command_parameter, 1);

		if (response_values.size() != 0)
		{
			// Expecting no response values.
			throw ResponseFormatException();
		}
	}

	// distance in meters, speed in meters per second.
	void Driver::cmdTRVL(double distance, double speed)
	{
		distance = round(metersToEncoderSteps(distance));
		clamp(distance, -32768.0, 32767.0);

		speed = round(metersToEncoderSteps(speed));
		clamp(speed, 0.0, 127.0);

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

	// angle in radians and wheel_speed in meters per second.
	void Driver::cmdTURN(double angle, double wheel_speed)
	{
		angle = round(radiansToDegrees(angle));
		clamp(angle, -32768.0, 32767.0);

		wheel_speed = round(metersToEncoderSteps(wheel_speed));
		clamp(wheel_speed, 1.0, 127.0);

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

	// rate in meters per second^2.
	void Driver::cmdACC(double rate)
	{
		rate = round(metersToEncoderSteps(rate));
		clamp(rate, 1.0, 255.0);
		
		uint32_t command_parameter = static_cast<uint32_t>(rate);

		std::vector<uint32_t> response_values = cmd("ACC", &command_parameter, 1);

		if (response_values.size() != 0)
		{
			// Expecting no response values.
			throw ResponseFormatException();
		}
	}

	// lwheel_speed and rwheel_speed in meters per second.
	void Driver::cmdSPD(double& lwheel_speed, double& rwheel_speed)
	{
		std::vector<uint32_t> response_values = cmd("SPD", nullptr, 0);

		if (response_values.size() != 2)
		{
			// Expecting 2 response values.
			throw ResponseFormatException();
		}

		if (response_values[0] > 0xFFFF || response_values[1] > 0xFFFF)
		{
			// Expecting 16 bit response values.
			throw ResponseValueException();
		}

		lwheel_speed = encoderStepsToMeters(static_cast<double>(static_cast<int16_t>(static_cast<uint16_t>(response_values[0]))));
		rwheel_speed = encoderStepsToMeters(static_cast<double>(static_cast<int16_t>(static_cast<uint16_t>(response_values[1]))));
	}

	// Returns the heading in radians.
	double Driver::cmdHEAD()
	{
		std::vector<uint32_t> response_values = cmd("HEAD", nullptr, 0);

		if (response_values.size() != 1)
		{
			// Expecting 1 response value.
			throw ResponseFormatException();
		}

		return degreesToRadians(static_cast<double>(response_values[0]));
	}

	// lwheel_distance and rwheel_distance in meters.
	void Driver::cmdDIST(double& lwheel_distance, double& rwheel_distance)
	{
		std::vector<uint32_t> response_values = cmd("DIST", nullptr, 0);

		if (response_values.size() != 2)
		{
			// Expecting 2 response values.
			throw ResponseFormatException();
		}

		lwheel_distance = encoderStepsToMeters(static_cast<double>(static_cast<int32_t>(response_values[0])));
		rwheel_distance = encoderStepsToMeters(static_cast<double>(static_cast<int32_t>(response_values[1])));
	}

	void Driver::cmdRST()
	{
		std::vector<uint32_t> response_values = cmd("RST", nullptr, 0);

		if (response_values.size() != 0)
		{
			// Expecting no response values.
			throw ResponseFormatException();
		}
	}

	void Driver::clamp(double& value, double min, double max) const
	{
		if (value < min)
		{
			value = min;
		}
		else
		{
			if (value > max)
			{
				value = max;
			}
		}
	}

	double Driver::metersToEncoderSteps(double value) const
	{
		return value*encoder_resolution_/(g_pi2*wheel_radius_);
	}

	double Driver::radiansToDegrees(double value) const
	{
		return value*360.0/g_pi2;
	}

	double Driver::encoderStepsToMeters(double value) const
	{
		return value*g_pi2*wheel_radius_/encoder_resolution_;
	}

	double Driver::degreesToRadians(double value) const
	{
		return value*g_pi2/360.0;
	}

} // namespace eddie_controller