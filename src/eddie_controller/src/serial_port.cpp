#include <cassert>
#include <termios.h>
#include <fcntl.h>
#include <unistd.h>
//#include <cstring>

#include "exceptions.h"
#include "serial_port.h"

namespace eddie_controller
{

	SerialPort::SerialPort() : tty_fd_(-1)
	{

	}

	SerialPort::~SerialPort()
	{
		disconnect();
	}

	void SerialPort::init(const char* port_name)
	{
		assert(port_name != nullptr);

		port_name_ = port_name;

		connect();
	}

	void SerialPort::connect()
	{
		disconnect();

		tty_fd_ = open(port_name_.c_str(), O_RDWR|O_NOCTTY);

		if (tty_fd_ < 0)
		{
			throw ConnectException();
		}

		if (!isatty(tty_fd_))
		{
			// The opened file is not a serial port.
			disconnect();
			throw ConnectException();
		}

		/*
		termios config;

		if (tcgetattr(tty_fd_, &config) < 0)
		{
			disconnect();
			throw ConnectException();
		}

		memset(&config, 0, sizeof(config));
		*/

		termios config = {};
		config.c_iflag = ICRNL; // Convert CR's to NL's.
		config.c_oflag = 0;
		config.c_cflag = CS8|CREAD|CLOCAL;
		config.c_lflag = ICANON;
		config.c_cc[VMIN] = 0;
		config.c_cc[VTIME] = 0;

		if(cfsetispeed(&config, B115200) < 0 || cfsetospeed(&config, B115200) < 0)
		{
			disconnect();
			throw ConnectException();
		}

		if(tcsetattr(tty_fd_, TCSANOW, &config) < 0)
		{
			disconnect();
			throw ConnectException();
		}

		usleep(5000);
	}

	void SerialPort::disconnect()
	{
		if (isConnected())
		{
			close(tty_fd_);
			tty_fd_ = -1;
		}
	}

	bool SerialPort::isConnected() const
	{
		return tty_fd_ >= 0;
	}

	size_t SerialPort::exchange(const char* command_data, size_t command_size, char* response_data, size_t max_response_size)
	{
		assert(command_data != nullptr);

		assert(command_size > 0);

		assert(command_data[command_size - 1] == '\r');

		assert(response_data != nullptr);

		assert(max_response_size > 0);

		if (!isConnected())
		{
			connect();
		}

		tcflush(tty_fd_, TCIOFLUSH);

		int write_res = write(tty_fd_, command_data, command_size);

		if (write_res <= 0)
		{
			disconnect();
			throw NotConnectedException();
		}
		
		fd_set set;
		FD_ZERO(&set);
		FD_SET(tty_fd_, &set);

		timeval timeout;
		timeout.tv_sec = 0;
		timeout.tv_usec = 500000; // Wait max. 0.5 seconds.

		int select_res = select(tty_fd_ + 1, &set, nullptr, nullptr, &timeout);

		if (select_res <= 0)
		{
			disconnect();
			throw NotConnectedException();
		}
		
		int read_res = read(tty_fd_, response_data, max_response_size);

		if (read_res <= 0)
		{
			disconnect();
			throw NotConnectedException();
		}

		// read_res is positive, so it is the number of received bytes.

		if (response_data[read_res - 1] != '\n')
		{
			// The last received byte must be '\n'.
			throw ResponseException();
		}

		response_data[read_res - 1] = '\r';

		return static_cast<size_t>(read_res);		
	}

} // namespace eddie_controller
