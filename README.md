# Motor Control Demo

Simple C++ utility that drives two DC motors through an L298N H-Bridge on a Raspberry Pi 5 using the libgpiod userspace GPIO stack.

## Wiring

- Motor A: `IN1` → GPIO 17, `IN2` → GPIO 27, `ENA` → GPIO 22 (PWM)
- Motor B: `IN3` → GPIO 23, `IN4` → GPIO 24, `ENB` → GPIO 25 (PWM)
- Connect the L298N `5V` and `12V` inputs according to your supply, and ensure grounds are common between the Raspberry Pi, the L298N board, and the motor power source.

## Dependencies

```bash
sudo apt update
sudo apt install libgpiod-dev g++
```

Optional: run `gpiodetect` to confirm which gpiochip exposes the main bank (Pi 5 typically reports `gpiochip4`).

## Build

```bash
cd /home/gaga/playground/motor
g++ -std=c++17 src/motor_control.cpp -o motor_control -lgpiodcxx -lgpiod -lpthread
```

## Run

```bash
sudo ./motor_control
```

The program prints the gpiochip it bound to on startup and uses a 100 Hz software PWM to drive `ENA`/`ENB`. Run it as root (or with the proper udev permissions) so it can request the lines.

Interactive commands:

- `forward`, `reverse`, `left`, `right`
- `speed <0-100>` to adjust PWM duty percentage (default 70)
- `stop` halts both motors
- `help` shows the command list
- `quit` exits and releases the GPIO lines

Always stop the motors before shutting down the program. When you are done, the GPIO lines are released automatically, but you can also power down the L298N board for safety.

