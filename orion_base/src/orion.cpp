#include "orion_base/orion.hpp"
#include <chrono>
#include <stdexcept>
#include <cstring>
#include <functional>


namespace orion
{
namespace base
{

// OpenCR firmware control-table addresses
namespace
{
  constexpr uint16_t ADDR_DEVICE_STATUS = 18;
  constexpr uint16_t ADDR_HEARTBEAT = 19;

  // Motor addresses
  constexpr uint16_t ADDR_MOTOR_CONNECT = 148;

  constexpr uint16_t ADDR_POSITION_L = 136;
  constexpr uint16_t ADDR_POSITION_R = 140;

  constexpr uint16_t ADDR_VELOCITY_L = 128;
  constexpr uint16_t ADDR_VELOCITY_R = 132;

  // IMU addresses
  constexpr uint16_t ADDR_GYRO_X = 60;
  constexpr uint16_t ADDR_GYRO_Y = 64;
  constexpr uint16_t ADDR_GYRO_Z = 68;

  constexpr uint16_t ADDR_ACCEL_X = 72;
  constexpr uint16_t ADDR_ACCEL_Y = 76;
  constexpr uint16_t ADDR_ACCEL_Z = 80;

  constexpr uint16_t ADDR_QUAT_W = 96;
  constexpr uint16_t ADDR_QUAT_X = 100;
  constexpr uint16_t ADDR_QUAT_Y = 104;
  constexpr uint16_t ADDR_QUAT_Z = 108;

}

// Constructor
Orion::Orion(const std::string & usb_port)
: Node("orion_base_node"),
  port_handler_(nullptr),
  packet_handler_(nullptr)
{
  RCLCPP_INFO(
    get_logger(),
    "Initializing Orion base node");

  // Create DYNAMIXEL SDK handlers
  port_handler_ =
    dynamixel::PortHandler::getPortHandler(
      usb_port.c_str());

  packet_handler_ =
    dynamixel::PacketHandler::getPacketHandler(2.0);

  // Connect to OpenCR
  if (!connect_opencr()) {
    throw std::runtime_error(
      "Failed to communicate with OpenCR");
  }

  // Read device status
  check_device_status();

  // Start heartbeat timer (100 ms)
  heartbeat_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(100),
    std::bind(&Orion::heartbeat_callback, this));

  // Start sensor timer (100 ms)
  sensor_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(100),
    std::bind(&Orion::sensor_timer_callback, this));

  RCLCPP_INFO(
    get_logger(),
    "Orion base initialization complete");
}


// Destructor
Orion::~Orion()
{
  if (port_handler_ != nullptr) {
    port_handler_->closePort();
  }
}


// Connect to OpenCR
bool Orion::connect_opencr()
{
  // Open serial port
  if (!port_handler_->openPort()) {
    RCLCPP_ERROR(
      get_logger(),
      "Failed to open OpenCR USB port");

    return false;
  }

  RCLCPP_INFO(
    get_logger(),
    "USB port opened successfully");

  // Set baud rate
  if (!port_handler_->setBaudRate(BAUD_RATE)) {
    RCLCPP_ERROR(
      get_logger(),
      "Failed to set baud rate");

    return false;
  }

  // Ping OpenCR ID 200
  uint16_t model_number = 0;
  uint8_t dxl_error = 0;

  int result = packet_handler_->ping(
    port_handler_,
    OPENCR_ID,
    &model_number,
    &dxl_error);

  if (result != COMM_SUCCESS || dxl_error != 0) {
    RCLCPP_ERROR(
      get_logger(),
      "OpenCR ID %u did not respond correctly: %s, error=%u",
      static_cast<unsigned>(OPENCR_ID),
      packet_handler_->getTxRxResult(result),
      static_cast<unsigned>(dxl_error));

    return false;
  }

  RCLCPP_INFO(
    get_logger(),
    "Successfully connected to OpenCR ID %u",
    static_cast<unsigned>(OPENCR_ID));

  RCLCPP_INFO(
    get_logger(),
    "OpenCR model number: %u",
    static_cast<unsigned>(model_number));

  return true;
}


// Read OpenCR device status
void Orion::check_device_status()
{
  uint8_t status = 0;
  uint8_t dxl_error = 0;

  int result = packet_handler_->read1ByteTxRx(
    port_handler_,
    OPENCR_ID,
    ADDR_DEVICE_STATUS,
    &status,
    &dxl_error);

  if (result == COMM_SUCCESS && dxl_error == 0) {
    RCLCPP_INFO(
      get_logger(),
      "OpenCR device status: %d",
      static_cast<int8_t>(status));

    if (static_cast<int8_t>(status) == -1) {
      RCLCPP_WARN(
        get_logger(),
        "OpenCR reports a motor connection problem");
    }
  } else {
    RCLCPP_WARN(
      get_logger(),
      "Unable to read OpenCR device status");
  }
}


// Heartbeat callback
void Orion::heartbeat_callback()
{
  uint8_t dxl_error = 0;

  int result = packet_handler_->write1ByteTxRx(
    port_handler_,
    OPENCR_ID,
    ADDR_HEARTBEAT,
    heartbeat_count_,
    &dxl_error);

  if (result != COMM_SUCCESS || dxl_error != 0) {
    RCLCPP_WARN(
      get_logger(),
      "OpenCR heartbeat communication failed");
  }

  heartbeat_count_++;
}

// Read 32-bit data
bool Orion::read_uint32(uint16_t address, uint32_t & value)
{
    uint8_t dxl_error = 0;

    int result = packet_handler_->read4ByteTxRx(
        port_handler_,
        OPENCR_ID,
        address,
        &value,
        &dxl_error);

    if (result != COMM_SUCCESS || dxl_error != 0) {

        RCLCPP_WARN(
            get_logger(),
            "Failed to read address %u: %s, device error=%u",
            static_cast<unsigned>(address),
            packet_handler_->getTxRxResult(result),
            static_cast<unsigned>(dxl_error));

        return false;
    }

    return true;
}


float Orion::uint32_to_float(uint32_t raw)
{
    float value;

    std::memcpy(&value, &raw, sizeof(float));

    return value;
}

void Orion::read_motor_states()
{
    uint32_t pos_l_raw = 0;
    uint32_t pos_r_raw = 0;

    uint32_t vel_l_raw = 0;
    uint32_t vel_r_raw = 0;

    // Read encoder positions
    bool pos_l_ok = read_uint32(ADDR_POSITION_L, pos_l_raw);
    bool pos_r_ok = read_uint32(ADDR_POSITION_R, pos_r_raw);

    // Read motor velocities
    bool vel_l_ok = read_uint32(ADDR_VELOCITY_L, vel_l_raw);
    bool vel_r_ok = read_uint32(ADDR_VELOCITY_R, vel_r_raw);

    if (!(pos_l_ok && pos_r_ok && vel_l_ok && vel_r_ok)) {
        RCLCPP_WARN(
            get_logger(),
            "Unable to read complete motor state");

        return;
    }

    // Interpret the raw values as signed integers
    int32_t position_left = 0;
    int32_t position_right = 0;

    int32_t velocity_left = 0;
    int32_t velocity_right = 0;

    std::memcpy(&position_left, &pos_l_raw, sizeof(position_left));
    std::memcpy(&position_right, &pos_r_raw, sizeof(position_right));

    std::memcpy(&velocity_left, &vel_l_raw, sizeof(velocity_left));
    std::memcpy(&velocity_right, &vel_r_raw, sizeof(velocity_right));

    RCLCPP_INFO(
        get_logger(),
        "Motor L: position=%ld velocity=%ld | "
        "Motor R: position=%ld velocity=%ld",
        static_cast<long>(position_left),
        static_cast<long>(velocity_left),
        static_cast<long>(position_right),
        static_cast<long>(velocity_right));
}


void Orion::read_imu()
{
    float gyro[3] = {};
    float accel[3] = {};
    float quat[4] = {};

    // Helper to read a floating-point control-table value
    auto read_float = [this](uint16_t address, float & value) -> bool
    {
        uint32_t raw = 0;

        if (!read_uint32(address, raw)) {
            return false;
        }

        value = uint32_to_float(raw);
        return true;
    };

    // Read angular velocity
    bool success =
        read_float(ADDR_GYRO_X, gyro[0]) &&
        read_float(ADDR_GYRO_Y, gyro[1]) &&
        read_float(ADDR_GYRO_Z, gyro[2]) &&

        // Read linear acceleration
        read_float(ADDR_ACCEL_X, accel[0]) &&
        read_float(ADDR_ACCEL_Y, accel[1]) &&
        read_float(ADDR_ACCEL_Z, accel[2]) &&

        // Read orientation quaternion
        read_float(ADDR_QUAT_W, quat[0]) &&
        read_float(ADDR_QUAT_X, quat[1]) &&
        read_float(ADDR_QUAT_Y, quat[2]) &&
        read_float(ADDR_QUAT_Z, quat[3]);

    if (!success) {
        RCLCPP_WARN(
            get_logger(),
            "Unable to read complete IMU data");

        return;
    }

    RCLCPP_INFO(
        get_logger(),
        "IMU Gyro: X=%.3f Y=%.3f Z=%.3f",
        gyro[0], gyro[1], gyro[2]);

    RCLCPP_INFO(
        get_logger(),
        "IMU Accel: X=%.3f Y=%.3f Z=%.3f",
        accel[0], accel[1], accel[2]);

    RCLCPP_INFO(
        get_logger(),
        "IMU Quaternion: W=%.3f X=%.3f Y=%.3f Z=%.3f",
        quat[0], quat[1], quat[2], quat[3]);
}


// Read the Motor and IMU periodically
void Orion::sensor_timer_callback()
{
    read_motor_states();

    read_imu();
}


}  // namespace base
}  // namespace orion