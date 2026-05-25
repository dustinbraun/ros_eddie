#ifndef EDDIE_CONTROLLER_EXCEPTIONS_H
#define EDDIE_CONTROLLER_EXCEPTIONS_H

#include <string>

namespace eddie_controller
{

	class Exception
	{

	};

	class ConnectException : public Exception
	{
		
	};

	class NotConnectedException : public Exception
	{

	};

	class CommandException : public Exception
	{

	};

	class CommandOverflowException : public CommandException
	{

	};

	class ResponseException : public Exception
	{

	};

	class ResponseValueException : public ResponseException
	{

	};

	class ResponseFormatException : public Exception
	{

	};

	class ResponseOverflowException : public ResponseException
	{

	};

	class ErrorResponseException : public ResponseException
	{
	public:
		ErrorResponseException(const std::string& error_message) : error_message_(error_message)
		{

		}

		const char* getErrorMessage() const
		{
			return error_message_.c_str();
		}

	private:
		std::string error_message_;
	};

} // namespace eddie_controller

#endif // EDDIE_CONTROLLER_EXCEPTIONS_H
