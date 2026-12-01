#include <algorithm>
#include <cerrno>
#include <cmath>
#include <fstream>
#include <iostream>
#include <iterator>
#include <numbers>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>
#include <vector>

#include "arctos_can/udp_can.hpp"
#include "arctos_hardware_interface/mks_can_protocol.hpp"
#include "arctos_hardware_interface/mks_client.hpp"
#include "hardware_interface/component_parser.hpp"
#include "hardware_interface/system_interface.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"

namespace {
using namespace std::chrono_literals;
using namespace arctos_hardware_interface;
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void test_transaction(uint16_t port) {
    arctos_can::UdpCanTransport transport({.port = port});
    MksClient client(transport);
    const auto request = make_read_position_frame(1);
    const auto response = client.transact(request, 2s);
    require(response && parse_position_reply(*response) == -2, "Invalid decoded UDP feedback");
    std::cout << "POSITION -2" << std::endl;
    require(!client.transact(request, 100ms), "Expected a transaction timeout");
    std::cout << "TIMEOUT" << std::endl;

    // The test harness stops the broker before allowing the next send. Linux reports ICMP
    // port-unreachable on the connected loopback UDP socket as a transport error.
    std::string command;
    require(static_cast<bool>(std::getline(std::cin, command)) && command == "broker stopped",
            "Missing shutdown handshake");
    try {
        (void)client.transact(request, 2s);
        throw std::runtime_error("Socket failure was reported as a response or timeout");
    } catch (const std::system_error& error) {
        require(error.code().value() == ECONNREFUSED, "Unexpected socket failure");
        std::cout << "TRANSPORT_ERROR" << std::endl;
    }
}

void verify_all_disabled(uint16_t port, const std::vector<uint16_t>& ids);

void test_emulator_motion(hardware_interface::SystemInterface& plugin, uint16_t port,
                          const std::string& mode) {
    // Expected coordinates calculated independently from the active X-axis ratio and
    // the manual's 16384 counts per turn. The emulator holds motor coordinates only.
    constexpr double radians_per_count = 2.0 * std::numbers::pi / (16384.0 * 13.5);
    constexpr double start = 4096.0 * radians_per_count;
    constexpr double goal = 12288.0 * radians_per_count;
    require(std::abs(plugin.get_state("X_joint/position") - start) < 1e-9,
            "Activation failed to synchronize the nonzero encoder");
    const bool stalled = mode == "emulator-stalled";
    const bool communication_loss = mode == "emulator-feedback-loss";
    {
        arctos_can::UdpCanTransport observer({.port = port});
        MksClient client(observer);
        const arctos_can::CanFrame read_enable{.arbitration_id = 1, .dlc = 2, .data = {0x3a, 0x3b}};
        const auto status = client.transact(read_enable, 1s);
        require(status && status->data[1] == 1, "Wrong device enable state");
    }

    const rclcpp::Time time(0);
    const rclcpp::Duration period(0, 0);
    plugin.set_command("X_joint/position", goal);
    require(plugin.write(time, period) == return_type::OK, "Write failed");
    if (stalled) {
        for (int index = 0; index < 5; ++index) {
            require(plugin.read(time, period) == return_type::OK,
                    "Mechanically stalled device stopped reporting");
        }
        require(std::abs(plugin.get_state("X_joint/position") - start) < 1e-9,
                "Mechanically stalled motor reported movement");
        arctos_can::UdpCanTransport observer({.port = port});
        MksClient client(observer);
        const arctos_can::CanFrame read_stall{.arbitration_id = 1, .dlc = 2, .data = {0x3e, 0x3f}};
        const auto status = client.transact(read_stall, 1s);
        require(status && status->data[1] == 1, "Stall state was not reported");
        std::cout << "MOTION_REJECTED_STALL_FEEDBACK_STATIONARY" << std::endl;
        return;
    }
    if (communication_loss) {
        std::this_thread::sleep_for(10ms);
        require(plugin.read(time, period) == return_type::OK,
                "One lost position response should remain below the failure threshold");
        require(std::abs(plugin.get_state("X_joint/position") - start) < 1e-9,
                "Dropped position reply changed state to a fabricated value");
        std::this_thread::sleep_for(10ms);
        require(plugin.read(time, period) == return_type::OK,
                "Position feedback did not recover after transient response loss");
        require(plugin.get_state("X_joint/position") > start + 1e-5,
                "Recovered response did not update moving feedback");
        bool recovered = false;
        const auto deadline = MksClient::Clock::now() + 3s;
        while (MksClient::Clock::now() < deadline) {
            std::this_thread::sleep_for(10ms);
            const auto result = plugin.read(time, period);
            if (result == return_type::ERROR) {
                require(recovered, "Communication loss was reported before any motor motion");
                const auto state = plugin.get_state("X_joint/position");
                require(std::isfinite(state), "Historical feedback was overwritten");
                const auto deactivated = plugin.on_deactivate(rclcpp_lifecycle::State{});
                require(deactivated == CallbackReturn::ERROR,
                        "Silent motor disablement was incorrectly confirmed");
                verify_all_disabled(port, {2, 3, 4, 5, 6});
                std::cout << "FEEDBACK_LOSS_DETECTED_DISABLE_UNCONFIRMED" << std::endl;
                return;
            }
            const auto position = plugin.get_state("X_joint/position");
            recovered |= position > start + 1e-5;
        }
        throw std::runtime_error("Feedback-loss threshold did not trigger within deadline");
    }

    if (mode == "emulator-blocked") {
        require(plugin.read(time, period) == return_type::OK, "Blocked device stopped reporting");
        require(std::abs(plugin.get_state("X_joint/position") - start) < 1e-9,
                "Rejected enable allowed motion");
        std::cout << "ENABLE_REJECTED_PLUGIN_ACTIVATED" << std::endl;
        return;
    }

    bool intermediate = false;
    bool reached = false;
    const auto deadline = MksClient::Clock::now() + 4s;
    while (MksClient::Clock::now() < deadline) {
        require(plugin.read(time, period) == return_type::OK, "Polling failed");
        const auto position = plugin.get_state("X_joint/position");
        const auto velocity = plugin.get_state("X_joint/velocity");
        require(position >= start - 1e-9 && position <= goal + 1e-9,
                "Unexpected encoder overshoot");
        intermediate |= position > start + 1e-4 && position < goal - 1e-4 && velocity > 0;
        if (std::abs(position - goal) < 1e-9 && velocity == 0) {
            reached = true;
            break;
        }
    }
    require(intermediate && reached, "Missing intermediate motion or completed position");
    std::vector<double> poll_ms;
    for (int i = 0; i < 200; ++i) {
        const auto before = MksClient::Clock::now();
        require(plugin.read(time, period) == return_type::OK, "Six-axis poll failed");
        poll_ms.push_back(
            std::chrono::duration<double, std::milli>(MksClient::Clock::now() - before).count());
    }
    // Join afresh while the plugin is idle. The shared bus also delivers replies to
    // other participants, and MKS cannot distinguish queued replies with the same ID/code.
    arctos_can::UdpCanTransport observer({.port = port});
    MksClient client(observer);
    std::vector<double> reference_ms;
    for (int i = 0; i < 200; ++i) {
        const auto before = MksClient::Clock::now();
        const auto response = client.transact(make_read_position_frame(1), 1s);
        require(response && parse_position_reply(*response) == 12288,
                "Wrong final wire coordinate");
        reference_ms.push_back(
            std::chrono::duration<double, std::milli>(MksClient::Clock::now() - before).count());
    }
    std::sort(reference_ms.begin(), reference_ms.end());
    std::sort(poll_ms.begin(), poll_ms.end());
    std::cout << "TIMING " << (reference_ms[99] + reference_ms[100]) * 0.5 << ' '
              << reference_ms[189] << ' ' << reference_ms.back() << ' '
              << (poll_ms[99] + poll_ms[100]) * 0.5 << ' ' << poll_ms[189] << ' ' << poll_ms.back()
              << std::endl;
}

void verify_all_disabled(uint16_t port, const std::vector<uint16_t>& ids) {
    arctos_can::UdpCanTransport observer({.port = port});
    MksClient client(observer);
    for (const auto id : ids) {
        const auto response = client.transact(make_read_enabled_state_frame(id), 500ms);
        const auto message =
            "Production lifecycle did not confirm CAN ID " + std::to_string(id) + " disabled";
        require(response && parse_enabled_state_reply(*response, id) == false, message.c_str());
    }
}

void test_plugin(const std::string& mode, uint16_t port, const std::string& invalid_parameters) {
    const auto transport_parameters = mode == "invalid"
                                          ? invalid_parameters
                                          : "<param name='can_transport'>udp</param>"
                                            "<param name='can_broker_host'>127.0.0.1</param>"
                                            "<param name='can_broker_port'>" +
                                                std::to_string(port) + "</param>";
    std::string urdf = R"(
<robot name="udp_probe">
  <link name="base"/>
  <link name="tip"/>
  <joint name="axis" type="continuous"><parent link="base"/><child link="tip"/></joint>
  <ros2_control name="udp_probe" type="system">
    <hardware>
      <plugin>arctos_interface/ArctosInterface</plugin>
      <param name="can_timeout_ms">1000</param>
)" + transport_parameters +
                       R"(
    </hardware>
    <joint name="axis">
      <param name="motor_id">1</param>
      <param name="gear_ratio">1</param>
      <command_interface name="position"/>
      <command_interface name="velocity"/>
      <state_interface name="position"/>
      <state_interface name="velocity"/>
    </joint>
  </ros2_control>
</robot>)";
    const bool emulator = mode == "emulator" || mode == "emulator-blocked" ||
                          mode == "emulator-partial" || mode == "emulator-stalled" ||
                          mode == "emulator-feedback-loss";
    if (emulator) {
        std::ifstream input(invalid_parameters);
        require(static_cast<bool>(input), "Could not open the emulator test URDF");
        urdf.assign(std::istreambuf_iterator<char>(input), {});
    }
    const auto info = hardware_interface::parse_control_resources_from_urdf(urdf);
    if (emulator) {
        const auto& settings = info.at(0).hardware_parameters;
        require(info.at(0).joints.size() == 6 && settings.at("can_transport") == "udp" &&
                    settings.at("can_broker_host") == "127.0.0.1" &&
                    settings.at("can_broker_port") == std::to_string(port),
                "Emulator test requires six axes on the specified loopback broker");
    }
    pluginlib::ClassLoader<hardware_interface::SystemInterface> loader(
        "hardware_interface", "hardware_interface::SystemInterface");
    auto plugin = loader.createUniqueInstance("arctos_interface/ArctosInterface");
    rclcpp::executors::SingleThreadedExecutor::SharedPtr executor =
        std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    hardware_interface::HardwareComponentParams params;
    params.hardware_info = info.at(0);
    params.clock = std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);
    params.executor = executor;
    const auto initialized = plugin->init(params);
    if (mode == "invalid") {
        require(initialized == CallbackReturn::ERROR, "Accepted conflicting transport parameters");
        std::cout << "REJECTED" << std::endl;
        return;
    }
    require(initialized == CallbackReturn::SUCCESS, "Plugin rejected valid UDP configuration");
    (void)plugin->on_export_state_interfaces();
    (void)plugin->on_export_command_interfaces();

    const rclcpp_lifecycle::State state;
    const auto configured = plugin->on_configure(state);
    if (mode == "unavailable") {
        require(configured == CallbackReturn::ERROR, "Configured without a broker acknowledgement");
        require(plugin->on_cleanup(state) == CallbackReturn::SUCCESS, "Failed cleanup after error");
        std::cout << "UNAVAILABLE" << std::endl;
        return;
    }
    require(configured == CallbackReturn::SUCCESS, "Plugin failed to register with UDP broker");
    const auto activation = plugin->on_activate(state);
    if (mode == "emulator-blocked") {
        require(activation == CallbackReturn::ERROR,
                "Production plugin accepted a rejected motor enable");
        verify_all_disabled(port, {1});
        std::cout << "ACTIVATION_REJECTED_ROLLBACK_CONFIRMED" << std::endl;
    } else if (mode == "emulator-partial") {
        require(activation == CallbackReturn::ERROR,
                "Production plugin accepted a partially failed motor startup");
        verify_all_disabled(port, {1, 2});
        std::cout << "PARTIAL_ACTIVATION_ROLLBACK_CONFIRMED" << std::endl;
    } else {
        require(activation == CallbackReturn::SUCCESS, "Activation failed");
    }
    const rclcpp::Time time(0);
    const rclcpp::Duration period(0, 0);
    if (emulator &&
        (mode == "emulator" || mode == "emulator-stalled" || mode == "emulator-feedback-loss")) {
        test_emulator_motion(*plugin, port, mode);
        if (mode == "emulator-feedback-loss") {
            require(plugin->on_cleanup(state) == CallbackReturn::SUCCESS,
                    "Cleanup after communication loss failed");
            std::cout << "PLUGIN_OK" << std::endl;
            return;
        }
    } else if (!emulator) {
        require(plugin->read(time, period) == return_type::OK, "Read failed");
        const auto radians_per_count = 2.0 * std::numbers::pi / kEncoderCountsPerRev;
        require(std::abs(plugin->get_state("axis/position") + 2.0 * radians_per_count) < 1e-12,
                "Position state did not reflect the scripted reply");
        require(std::abs(plugin->get_state("axis/velocity") + 4.0 * std::numbers::pi) < 1e-12,
                "Velocity state did not reflect the scripted reply");
        plugin->set_command("axis/position", radians_per_count);
        require(plugin->write(time, period) == return_type::OK, "Write failed");
        require(plugin->write(time, period) == return_type::OK, "Repeated write failed");
    }
    require(plugin->on_deactivate(state) == CallbackReturn::SUCCESS,
            "Disablement could not be confirmed during deactivation");
    if (emulator) {
        verify_all_disabled(port, {1, 2, 3, 4, 5, 6});
    }
    require(plugin->on_cleanup(state) == CallbackReturn::SUCCESS, "Cleanup failed");
    require(plugin->read(time, period) == return_type::ERROR, "Closed transport still usable");
    require(plugin->on_configure(state) == CallbackReturn::SUCCESS, "Reconfiguration failed");
    require(plugin->on_shutdown(state) == CallbackReturn::SUCCESS, "Shutdown failed");
    std::cout << "PLUGIN_OK" << std::endl;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 3 || argc > 4) {
        return 2;
    }
    try {
        const auto number = std::stoi(argv[2]);
        require(number >= 1 && number <= 65535, "Invalid UDP port");
        const auto port = static_cast<uint16_t>(number);
        const std::string mode(argv[1]);
        if (mode == "transaction") {
            test_transaction(port);
        } else {
            require(mode == "plugin" || mode == "invalid" || mode == "unavailable" ||
                        mode == "emulator" || mode == "emulator-blocked" ||
                        mode == "emulator-partial" || mode == "emulator-stalled" ||
                        mode == "emulator-feedback-loss",
                    "Unknown test mode");
            rclcpp::init(0, nullptr);
            test_plugin(mode, port, argc == 4 ? argv[3] : "");
            rclcpp::shutdown();
        }
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
