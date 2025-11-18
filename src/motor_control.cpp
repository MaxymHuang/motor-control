#include <gpiod.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cctype>
#include <csignal>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>

namespace
{
constexpr std::array<const char*, 2> CHIP_CANDIDATES{"gpiochip4", "gpiochip0"};

constexpr unsigned IN1 = 17;
constexpr unsigned IN2 = 27;
constexpr unsigned ENA = 22;

constexpr unsigned IN3 = 23;
constexpr unsigned IN4 = 24;
constexpr unsigned ENB = 25;

constexpr unsigned DEFAULT_DUTY = 70;  // percentage 0-100
constexpr unsigned MAX_DUTY = 100;
constexpr std::chrono::milliseconds PWM_PERIOD{10};  // 100 Hz

std::atomic<bool> g_running{true};
std::atomic<unsigned> g_duty{DEFAULT_DUTY};
std::atomic<int> g_left_mode{0};   // -1 reverse, 0 stop, 1 forward
std::atomic<int> g_right_mode{0};  // -1 reverse, 0 stop, 1 forward

struct Motor
{
    gpiod::line::offset inA;
    gpiod::line::offset inB;
    gpiod::line::offset enable;
};

std::unique_ptr<gpiod::line_request> g_line_request;

gpiod::line::value toValue(bool active)
{
    return active ? gpiod::line::value::ACTIVE : gpiod::line::value::INACTIVE;
}

void writeLine(gpiod::line::offset offset, bool active)
{
    if (!g_line_request)
    {
        throw std::logic_error("GPIO line request is not initialised");
    }
    g_line_request->set_value(offset, toValue(active));
}

void setDirection(const Motor& motor, std::atomic<int>& mode, bool forward)
{
    mode = forward ? 1 : -1;
    writeLine(motor.inA, forward);
    writeLine(motor.inB, !forward);
}

void stopMotor(const Motor& motor, std::atomic<int>& mode)
{
    mode = 0;
    writeLine(motor.inA, false);
    writeLine(motor.inB, false);
    writeLine(motor.enable, false);
}

void pwmWorker(const Motor& left, const Motor& right, std::atomic<int>& left_mode, std::atomic<int>& right_mode)
{
    while (g_running)
    {
        const unsigned duty = std::min(g_duty.load(), MAX_DUTY);
        const bool left_active = left_mode.load() != 0;
        const bool right_active = right_mode.load() != 0;

        if (duty == 0 || (!left_active && !right_active))
        {
            writeLine(left.enable, false);
            writeLine(right.enable, false);
            std::this_thread::sleep_for(PWM_PERIOD);
            continue;
        }

        const auto on_time = (duty >= MAX_DUTY) ? PWM_PERIOD : PWM_PERIOD * duty / 100;
        const auto off_time = PWM_PERIOD - on_time;

        writeLine(left.enable, left_active);
        writeLine(right.enable, right_active);
        std::this_thread::sleep_for(on_time);

        writeLine(left.enable, false);
        writeLine(right.enable, false);
        if (off_time.count() > 0)
        {
            std::this_thread::sleep_for(off_time);
        }
    }

    writeLine(left.enable, false);
    writeLine(right.enable, false);
}

void signalHandler(int)
{
    g_running = false;
}

unsigned clampDuty(int value)
{
    if (value < 0)
    {
        return 0;
    }
    if (value > static_cast<int>(MAX_DUTY))
    {
        return MAX_DUTY;
    }
    return static_cast<unsigned>(value);
}

std::string toLower(std::string text)
{
    std::transform(text.begin(), text.end(), text.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return text;
}

void printHelp()
{
    std::cout << "Commands:\n"
              << "  forward          Move both motors forward\n"
              << "  reverse          Move both motors backward\n"
              << "  left             Pivot left (left motor backward, right motor forward)\n"
              << "  right            Pivot right (left motor forward, right motor backward)\n"
              << "  stop             Stop both motors\n"
              << "  speed <0-100>    Set duty cycle percentage (default 70)\n"
              << "  help             Show this help text\n"
              << "  quit             Exit program\n";
}
}  // namespace

int main()
{
    std::thread pwm_thread;

    try
    {
        std::unique_ptr<gpiod::chip> chip;
        const char* chip_name = nullptr;

        for (const char* candidate : CHIP_CANDIDATES)
        {
            try
            {
                std::filesystem::path path = std::string("/dev/") + candidate;
                chip = std::make_unique<gpiod::chip>(path);
                chip_name = candidate;
                break;
            }
            catch (const std::system_error&)
            {
                continue;
            }
        }

        if (!chip)
        {
            std::cerr << "Unable to open a GPIO chip. Run `gpiodetect` to list available chips.\n";
            return EXIT_FAILURE;
        }

        Motor left{IN1, IN2, ENA};
        Motor right{IN3, IN4, ENB};

        gpiod::request_config req_cfg;
        req_cfg.set_consumer("motor-control");

        gpiod::line::offsets offsets{IN1, IN2, ENA, IN3, IN4, ENB};
        gpiod::line::values initial_values(offsets.size(), gpiod::line::value::INACTIVE);

        gpiod::line_settings settings;
        settings.set_direction(gpiod::line::direction::OUTPUT)
                .set_drive(gpiod::line::drive::PUSH_PULL)
                .set_output_value(gpiod::line::value::INACTIVE);

        gpiod::line_config line_cfg;
        line_cfg.add_line_settings(offsets, settings);
        line_cfg.set_output_values(initial_values);

        auto builder = chip->prepare_request();
        builder.set_request_config(req_cfg);
        builder.set_line_config(line_cfg);
        g_line_request = std::make_unique<gpiod::line_request>(builder.do_request());

        std::cout << "Using GPIO chip: " << chip_name << '\n';

        stopMotor(left, g_left_mode);
        stopMotor(right, g_right_mode);

        std::signal(SIGINT, signalHandler);
        std::signal(SIGTERM, signalHandler);

        pwm_thread = std::thread(pwmWorker, std::cref(left), std::cref(right),
                                 std::ref(g_left_mode), std::ref(g_right_mode));

        printHelp();

        while (g_running)
        {
            std::cout << "> " << std::flush;
            std::string line;
            if (!std::getline(std::cin, line))
            {
                break;
            }

            std::istringstream iss(line);
            std::string command;
            iss >> command;
            command = toLower(command);

            if (command.empty())
            {
                continue;
            }

            if (command == "forward")
            {
                setDirection(left, g_left_mode, true);
                setDirection(right, g_right_mode, true);
            }
            else if (command == "reverse")
            {
                setDirection(left, g_left_mode, false);
                setDirection(right, g_right_mode, false);
            }
            else if (command == "left")
            {
                setDirection(left, g_left_mode, false);
                setDirection(right, g_right_mode, true);
            }
            else if (command == "right")
            {
                setDirection(left, g_left_mode, true);
                setDirection(right, g_right_mode, false);
            }
            else if (command == "stop")
            {
                stopMotor(left, g_left_mode);
                stopMotor(right, g_right_mode);
            }
            else if (command == "speed")
            {
                int value;
                if (iss >> value)
                {
                    g_duty = clampDuty(value);
                    std::cout << "Duty set to " << g_duty.load() << "%\n";
                }
                else
                {
                    std::cout << "Usage: speed <0-100>\n";
                }
            }
            else if (command == "help")
            {
                printHelp();
            }
            else if (command == "quit" || command == "exit")
            {
                break;
            }
            else
            {
                std::cout << "Unknown command. Type 'help' for options.\n";
            }
        }

        g_running = false;
        if (pwm_thread.joinable())
        {
            pwm_thread.join();
        }

        stopMotor(left, g_left_mode);
        stopMotor(right, g_right_mode);
    }
    catch (const std::exception& ex)
    {
        std::cerr << "libgpiod error: " << ex.what() << '\n';
        g_running = false;
        if (pwm_thread.joinable())
        {
            pwm_thread.join();
        }
        if (g_line_request)
        {
            try
            {
                Motor left{IN1, IN2, ENA};
                Motor right{IN3, IN4, ENB};
                stopMotor(left, g_left_mode);
                stopMotor(right, g_right_mode);
            }
            catch (...)
            {
                // Swallow cleanup errors during exception unwinding.
            }
        }
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}

