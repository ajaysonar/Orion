#ifndef ORION_BASE__ORION_HPP_
#define ORION_BASE__ORION_HPP_

#include <cstdint>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <dynamixel_sdk/dynamixel_sdk.h>

namespace orion
{
  namespace base
  {

    class Orion : public rclcpp::Node
    {
      public:

        explicit Orion(const std::string & usb_port);

        ~Orion() override;

      private:

        // OpenCR communication
        bool connect_opencr();

        void check_device_status();

        void heartbeat_callback();

        // Read motor and IMU data
        void read_motor_states();
        void read_imu();

        // Read one 32-bit control-table value
        bool read_uint32(uint16_t address, uint32_t & value);

        // Convert raw 32-bit data to float
        float uint32_to_float(uint32_t raw);

        // Periodic sensor reading
        void sensor_timer_callback();

        // OpenCR configuration
        static constexpr uint8_t OPENCR_ID = 200;
        static constexpr int BAUD_RATE = 1000000;

        // DYNAMIXEL SDK objects
        dynamixel::PortHandler * port_handler_;
        dynamixel::PacketHandler * packet_handler_;

        // Timer
        rclcpp::TimerBase::SharedPtr heartbeat_timer_;
        rclcpp::TimerBase::SharedPtr sensor_timer_;

        uint8_t heartbeat_count_ = 0;
    };

  }  // namespace base
}  // namespace orion

#endif
