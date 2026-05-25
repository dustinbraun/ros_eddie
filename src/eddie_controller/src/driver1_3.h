#ifndef EDDIE_CONTROLLER_DRIVER1_3_H
#define EDDIE_CONTROLLER_DRIVER1_3_H

#include "driver.h"

namespace eddie_controller
{

    class Driver1_3 : public Driver
    {
    public:
        void cmdWATCH(bool mode);

        void cmdTRVL(double distance, double speed);

        void cmdTURN(double angle, double wheel_speed);

        void cmdACC(double rate);
    };

} // namespace eddie_controller

#endif // EDDIE_CONTROLLER_DRIVER_1_3_H