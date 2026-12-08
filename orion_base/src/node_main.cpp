#include <rcutils/cmdline_parser.h>

#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include "orion_base/orion.hpp"

void help_print()
{
  printf("Orion base node\n");
  printf("orion_base_node [-i usb_port] [-h]\n");
  printf("options:\n");
  printf("-h : Print this help function.\n");
  printf("-i usb_port : USB port connected to OpenCR.\n");
}

int main(int argc, char * argv[])
{
  setvbuf(stdout, NULL, _IONBF, BUFSIZ);

  if (rcutils_cli_option_exist(argv, argv + argc, "-h")) {
    help_print();
    return 0;
  }

  rclcpp::init(argc, argv);

  // Default OpenCR USB port
  std::string usb_port = "/dev/ttyACM0";

  char * cli_options;
  cli_options = rcutils_cli_get_option(argv, argv + argc, "-i");

  if (nullptr != cli_options) {
    usb_port = std::string(cli_options);
  }

  // Create Orion node
  try {
    auto orion =
        std::make_shared<orion::base::Orion>(usb_port);

    rclcpp::spin(orion);

  } 
  catch (const std::exception & e) {

    RCLCPP_ERROR(
        rclcpp::get_logger("orion_base"),
        "Orion initialization failed: %s",
        e.what());
  }

  // Run the node
  //rclcpp::spin(orion);

  rclcpp::shutdown();

  return 0;
}
