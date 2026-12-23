#include "../include/filterSmooth.h"

FilterSmooth::FilterSmooth() : factor(0.0f) {
    cmd_filtered.twist.linear.x = 0.0;
    cmd_filtered.twist.linear.y = 0.0;
    cmd_filtered.twist.linear.z = 0.0;
    cmd_filtered.twist.angular.x = 0.0;
    cmd_filtered.twist.angular.y = 0.0;
    cmd_filtered.twist.angular.z = 0.0;
}

void FilterSmooth::update(geometry_msgs::msg::TwistStamped *input) {
    cmd_filtered.twist.linear.x = factor * cmd_filtered.twist.linear.x + (1.0f - factor) * input->twist.linear.x;
    cmd_filtered.twist.linear.y = factor * cmd_filtered.twist.linear.y + (1.0f - factor) * input->twist.linear.y;
    cmd_filtered.twist.linear.z = factor * cmd_filtered.twist.linear.z + (1.0f - factor) * input->twist.linear.z;
    cmd_filtered.twist.angular.x = factor * cmd_filtered.twist.angular.x + (1.0f - factor) * input->twist.angular.x;
    cmd_filtered.twist.angular.y = factor * cmd_filtered.twist.angular.y + (1.0f - factor) * input->twist.angular.y;
    cmd_filtered.twist.angular.z = factor * cmd_filtered.twist.angular.z + (1.0f - factor) * input->twist.angular.z;
}

geometry_msgs::msg::TwistStamped FilterSmooth::get() {
    return cmd_filtered;
}

float FilterSmooth::get(geometry_msgs::msg::TwistStamped *output) {
    *output = cmd_filtered;
    return factor;
}
