#ifndef EDDIE_CONTROLLER_ODOMETRY_H
#define EDDIE_CONTROLLER_ODOMETRY_H

namespace eddie_controller
{

    class Odometry
    {
    public:
        void init(double wheel_distance, double travelled_lwheel_distance, double travelled_rwheel_distance)
        {
            translation_x_ = 0.0;
            translation_y_ = 0.0;

            rotation_ = 0.0;

            wheel_distance_ = wheel_distance;

            travelled_lwheel_distance_ = travelled_lwheel_distance;
            travelled_rwheel_distance_ = travelled_rwheel_distance;
        }

        void update(double travelled_lwheel_distance, double travelled_rwheel_distance)
        {
            double lwheel_dif = travelled_lwheel_distance - travelled_lwheel_distance_;
            double rwheel_dif = travelled_rwheel_distance - travelled_rwheel_distance_;

            travelled_lwheel_distance_ = travelled_lwheel_distance;
            travelled_rwheel_distance_ = travelled_rwheel_distance;

            double rotation_dif = (rwheel_dif - lwheel_dif)/wheel_distance_;

            double translation_dif = (rwheel_dif + lwheel_dif)*0.5;

            translation_x_ += translation_dif*cos(rotation_ + rotation_dif*0.5);
            translation_y_ += translation_dif*sin(rotation_ + rotation_dif*0.5);

            rotation_ += rotation_dif;
        }

        double getTranslationX() const
        {
            return translation_x_;
        }

        double getTranslationY() const
        {
            return translation_y_;
        }

        double getRotation() const
        {
            return rotation_;
        }

    private:
        double wheel_distance_;

        double travelled_lwheel_distance_;
        double travelled_rwheel_distance_;

        double translation_x_;
        double translation_y_;

        double rotation_;
    };

} // namespace eddie_controller

#endif // EDDIE_CONTROLLER_ODOMETRY_H