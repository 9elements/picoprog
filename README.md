# Picoprog

Picoprog is a firmware for the Raspberry Pi Pico, STM32 BluePill, and ESP32-C3 boards that provides a USB-to-serial and USB-to-SPI bridge. It allows you to communicate with UART and SPI peripherals via USB.

## Prerequisites

Before you can compile and use Picoprog, you need to install the following dependencies:

- Rust and Cargo: Follow the instructions on the [official Rust website](https://www.rust-lang.org/tools/install) to install Rust and Cargo.
- Install flip-link and elf2uf2

```sh
# Only Linux
sudo apt install build-essential libudev-dev pkg-config

# All systems
cargo install flip-link elf2uf2-rs
```

## Compiling the Firmware

To compile the firmware, follow these steps:

1. Clone the repository:

```sh
git clone https://github.com/9elements/picoprog.git
cd picoprog
```

2. Build the firmware for your target device:

For Raspberry Pi Pico:
```sh
cd picoprog
cargo run --release
```

For STM32 BluePill:
```sh
cd bluepill-prog
cargo run --release
```

For ESP32-C3:
```sh
cd esp32c3
cargo build --release
```

3. The compiled binary will be located in:
   - Pico: `target/thumbv6m-none-eabi/release` directory
   - BluePill: `target/thumbv7m-none-eabi/release` directory
   - ESP32-C3: `target/riscv32imc-unknown-none-elf/release` directory

## Flashing the Firmware

### Raspberry Pi Pico

To flash the firmware onto the Raspberry Pi Pico, follow these steps:

1. Connect the Raspberry Pi Pico to your computer while holding the BOOTSEL button. This will put the Pico into USB mass storage mode.

2. Copy the UF2 file to the Pico:

```sh
# Linux
cp target/thumbv6m-none-eabi/release/picoprog.uf2 /media/$USER/RPI-RP2/

# macOS
cp target/thumbv6m-none-eabi/release/picoprog.uf2 /Volumes/RPI-RP2/
```

3. The Pico will automatically reboot and start running the new firmware.

### STM32 BluePill

To flash the firmware onto the STM32 BluePill, you'll need an ST-Link programmer or similar:

1. Connect the ST-Link to the BluePill's SWD pins (SWDIO, SWCLK, GND, 3.3V).

2. Have probe-rs installed

3. Use probe-rs with cargo
```sh
cd bluepill-prog
cargo run --release
```

### ESP32c3

To flash the firmware onto an ESP32c3:

1. Connect to your ESP32c3's USB port.

2. Have espflash installed.

3. Run the flasher
```sh
cd esp32c3
cargo run --release
```

## Usage

Once the firmware is running on the Raspberry Pi Pico, you can use any terminal program to communicate with the UART and SPI peripherals via USB. The device will appear as a USB CDC (Communications Device Class) device. Currently `/dev/ttyACM0` (macOS: `/dev/tty.usbmodemOSFC20241`) is a debug console that prints information about the picos current operation.

### UART Communication

To communicate with the UART peripheral, open the corresponding serial port (e.g., `/dev/ttyACM1` on Linux, `/dev/tty.usbmodemOSFC20243` on macOS) with your terminal program.

The UART baud rate can be selected by the host through the standard USB CDC ACM line coding request, so any standard terminal program or Linux command can configure it. The firmware defaults to 115200 baud until the host selects a different rate, and the PIO UART supports 8N1 framing only.

Since the USB CDC ACM specification has no standard request to query a device's supported baud rates, the supported rates are documented here:

- Standard Linux baud rates from **300** through **4000000** baud are supported:
  `300, 600, 1200, 1800, 2400, 4800, 9600, 19200, 38400, 57600, 115200, 230400, 460800, 500000, 576000, 921600, 1000000, 1152000, 1500000, 2000000, 2500000, 3000000, 3500000, 4000000`
- Custom rates via `BOTHER` (e.g. `stty` with a numeric speed) are supported from **239** to **15625000** baud. Rates outside this range are ignored and the previous rate is kept.
- Standard Linux rates below 300 baud (50, 75, 110, 134, 150, 200) are below the minimum divider-supported rate and are not supported.

On Linux you can check the currently configured rate and set a new one with `stty` or `cu`:

```sh
# Show the currently active baud rate
stty -F /dev/ttyACM1 speed

# Set the baud rate (for example 1500000 baud)
stty -F /dev/ttyACM1 1500000

# Or open the port directly with cu at the desired baud rate
cu -l /dev/ttyACM1 -s 1500000
```

The rate can be changed while the port is open (for example from another terminal with `stty` or from your terminal program), and the new rate is applied to both UART TX and RX.

### Using Flashrom or Flashprog

To interact with the Raspberry Pi Pico for reading and writing SPI flash chips, you can use tools like `flashrom` or `flashprog`. These tools support the `serprog` protocol, which allows communication over a serial interface.

1. Install `flashrom` or `flashprog` e.g.:

```sh
# Debian or Debian-based Linux distributions
sudo apt-get install flashrom

# macOS with Homebrew
brew install flashrom
```

2. Use the following command to read from the SPI flash chip:

```sh
flashrom -p serprog:dev=/dev/ttyACM2 -r backup.bin
```

This command reads the contents of the SPI flash chip and saves it to `backup.bin`.

3. Use the following command to write to the SPI flash chip:

```sh
flashrom -p serprog:dev=/dev/ttyACM2 -w firmware.bin
```

This command writes the contents of `firmware.bin` to the SPI flash chip.

Make sure to replace `/dev/ttyACM2` with the correct serial port if your device is connected to a different port or if you're on a different operating system (on macOS it will be `/dev/tty.usbmodemOSFC20245`).

## License

This project is licensed under the Apache 2.0 License. See the [LICENSE](LICENSE) file for details.
