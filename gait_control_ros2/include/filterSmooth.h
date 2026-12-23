#ifndef FILTERSMOOTH_H__
#define FILTERSMOOTH_H__

#include <geometry_msgs/msg/twist_stamped.hpp>

class FilterSmooth {
 public:
    FilterSmooth();
    ~FilterSmooth() = default;

    void setFactor(float factor) { this->factor = factor; }
    void update(geometry_msgs::msg::TwistStamped *input);
    float get(geometry_msgs::msg::TwistStamped *output);
    geometry_msgs::msg::TwistStamped get();

 private:
    geometry_msgs::msg::TwistStamped cmd_filtered;
    float factor;
};

#endif
