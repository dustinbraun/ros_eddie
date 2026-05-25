#ifndef EDDIE_CONTROLLER_SERIAL_PORT_H
#define EDDIE_CONTROLLER_SERIAL_PORT_H

#include <cstddef>
#include <string>

namespace eddie_controller
{

	class SerialPort
	{
	public:
		SerialPort();
		
		~SerialPort();

		void init(const char* port_name);

		void connect();

		void disconnect();

		bool isConnected() const;

		size_t exchange(const char* command_data, size_t command_size, char* response_data, size_t max_response_size);

	private:
		int tty_fd_;

		std::string port_name_;
	};

} // namespace eddie_controller

#endif // EDDIE_CONTROLLER_SERIAL_PORT_H