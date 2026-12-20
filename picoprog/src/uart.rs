use embassy_futures::join::join;
use embassy_futures::select::{select, Either};
use embassy_rp::clocks::clk_sys_freq;
use embassy_rp::pac::PIO0;
use embassy_rp::peripherals::USB;
use embassy_rp::pio::{Instance as PioInstance, Pio};
use embassy_rp::pio_programs::uart::{PioUartRx, PioUartRxProgram, PioUartTx, PioUartTxProgram};
use embassy_rp::usb::Driver;
use embassy_rp::usb::Instance as UsbInstance;
use embassy_sync::blocking_mutex::raw::NoopRawMutex;
use embassy_sync::pipe::{Pipe, Reader, Writer};
use embassy_usb::class::cdc_acm::{CdcAcmClass, ControlChanged, LineCoding};
use embassy_usb::driver::EndpointError;
use fixed::types::extra::U8;
use fixed::FixedU32;

use crate::UartResources;

const DEFAULT_BAUD_RATE: u32 = 115_200;

/// The PIO UART programs need 8 PIO cycles per bit.
const PIO_CYCLES_PER_BIT: u64 = 8;

/// The PIO clock divider is an unsigned 24.8 fixed-point number, but the
/// RP2040 CLKDIV register only has 16 integer bits (maximum 65535.996).
const MIN_CLOCK_DIVIDER_BITS: u64 = 1 << 8;
const MAX_CLOCK_DIVIDER_BITS: u64 = 0x00FF_FFFF;

/// Standard Linux baud rates (B300..=B4000000) that fit into the PIO divider range.
pub const SUPPORTED_STANDARD_BAUD_RATES: &[u32] = &[
    300, 600, 1200, 1800, 2400, 4800, 9600, 19200, 38400, 57600, 115200, 230400, 460800, 500000,
    576000, 921600, 1000000, 1152000, 1500000, 2000000, 2500000, 3000000, 3500000, 4000000,
];

pub struct Disconnected {}

impl From<EndpointError> for Disconnected {
    fn from(val: EndpointError) -> Self {
        match val {
            EndpointError::BufferOverflow => panic!("USB buffer overflow"),
            EndpointError::Disabled => Disconnected {},
        }
    }
}

#[embassy_executor::task]
pub async fn uart_task(class: CdcAcmClass<'static, Driver<'static, USB>>, r: UartResources) {
    let Pio {
        mut common,
        sm0,
        sm1,
        ..
    } = Pio::new(r.peripheral, crate::Irqs);

    let tx_prog = PioUartTxProgram::new(&mut common);
    let mut uart_tx = PioUartTx::new(DEFAULT_BAUD_RATE, &mut common, sm0, r.tx, &tx_prog);

    let rx_prog = PioUartRxProgram::new(&mut common);
    let mut uart_rx = PioUartRx::new(DEFAULT_BAUD_RATE, &mut common, sm1, r.rx, &rx_prog);

    // Use the exact fractional divider for the default rate as well.
    let _ = set_baud_rate(DEFAULT_BAUD_RATE);
    log::info!(
        "[UART]: Supported standard baud rates: {:?}",
        SUPPORTED_STANDARD_BAUD_RATES
    );

    let mut usb_pipe: Pipe<NoopRawMutex, 64> = Pipe::new();
    let (mut usb_pipe_reader, mut usb_pipe_writer) = usb_pipe.split();

    let mut uart_pipe: Pipe<NoopRawMutex, 64> = Pipe::new();
    let (mut uart_pipe_reader, mut uart_pipe_writer) = uart_pipe.split();

    let (mut usb_tx, mut usb_rx, mut control) = class.split_with_control();

    // Read + write from USB
    let usb_future = async {
        loop {
            log::debug!("[UART]: Wait for USB connection");
            usb_rx.wait_connection().await;
            log::debug!("[UART]: USB Connected");
            let _ = join(
                usb_read(&mut usb_rx, &mut control, &mut uart_pipe_writer),
                usb_write(&mut usb_tx, &mut usb_pipe_reader),
            )
            .await;
            log::debug!("[UART]: USB Disconnected");
        }
    };

    // Read + write from UART
    let uart_future = join(
        uart_read(&mut uart_rx, &mut usb_pipe_writer),
        uart_write(&mut uart_tx, &mut uart_pipe_reader),
    );

    join(usb_future, uart_future).await;
}

/// Read from the USB and write it to the UART TX pipe, while also applying
/// baud rate changes requested by the host via CDC ACM line coding.
async fn usb_read<'d, T: UsbInstance + 'd>(
    usb_rx: &mut embassy_usb::class::cdc_acm::Receiver<'d, Driver<'d, T>>,
    control: &mut ControlChanged<'d>,
    uart_pipe_writer: &mut embassy_sync::pipe::Writer<'_, NoopRawMutex, 64>,
) -> Result<(), Disconnected> {
    let mut buf = [0; 64];
    loop {
        let n = match select(control.control_changed(), usb_rx.read_packet(&mut buf)).await {
            Either::First(()) => {
                apply_line_coding(usb_rx.line_coding());
                continue;
            }
            Either::Second(result) => result?,
        };
        let data = &buf[..n];
        log::debug!("[UART]: USB IN: {:?}", data);
        (*uart_pipe_writer).write(data).await;
    }
}

/// Apply the baud rate from the USB CDC line coding to both PIO state machines.
fn apply_line_coding(coding: LineCoding) {
    let baud = coding.data_rate();
    if set_baud_rate(baud) {
        log::info!("[UART]: Baud rate set to {}", baud);
    } else {
        log::warn!(
            "[UART]: Unsupported baud rate {}, keeping previous rate",
            baud
        );
    }
}

/// Configure the clock dividers of the PIO UART TX (SM0) and RX (SM1) state machines.
fn set_baud_rate(baud: u32) -> bool {
    let Some(divider) = baud_to_clock_divider(baud) else {
        return false;
    };

    // The CLKDIV register stores the 24.8 fixed-point divider left-aligned.
    let clkdiv = divider.to_bits() << 8;
    let pio = &PIO0;
    pio.sm(0).clkdiv().write(|w| w.0 = clkdiv);
    pio.sm(1).clkdiv().write(|w| w.0 = clkdiv);
    true
}

/// Convert a baud rate to a 24.8 fixed-point PIO clock divider, rounded to the
/// nearest representable value. Returns `None` if the rate cannot be generated
/// within the PIO divider limits.
fn baud_to_clock_divider(baud: u32) -> Option<FixedU32<U8>> {
    if baud == 0 {
        return None;
    }

    let sys_clk = clk_sys_freq() as u64;
    let denominator = PIO_CYCLES_PER_BIT * baud as u64;
    let bits = ((sys_clk << 8) + denominator / 2) / denominator;

    if !(MIN_CLOCK_DIVIDER_BITS..=MAX_CLOCK_DIVIDER_BITS).contains(&bits) {
        return None;
    }

    Some(FixedU32::<U8>::from_bits(bits as u32))
}

/// Read from the USB TX pipe and write it to the USB
async fn usb_write<'d, T: UsbInstance + 'd>(
    usb_tx: &mut embassy_usb::class::cdc_acm::Sender<'d, Driver<'d, T>>,
    usb_pipe_reader: &mut Reader<'_, NoopRawMutex, 64>,
) -> Result<(), Disconnected> {
    let mut buf = [0; 64];
    loop {
        let n = (*usb_pipe_reader).read(&mut buf).await;
        let data = &buf[..n];
        log::debug!("[UART]: USB OUT: {:?}", data);
        usb_tx.write_packet(data).await?;
    }
}

/// Read from the UART and write it to the USB TX pipe
async fn uart_read<PIO: PioInstance, const SM: usize>(
    uart_rx: &mut PioUartRx<'_, PIO, SM>,
    usb_pipe_writer: &mut Writer<'_, NoopRawMutex, 64>,
) -> ! {
    loop {
        let byte = uart_rx.read_u8().await;
        let data = &[byte];
        log::debug!("[UART]: UART IN: {:?}", data);
        (*usb_pipe_writer).write(data).await;
    }
}

/// Read from the UART TX pipe and write it to the UART
async fn uart_write<PIO: PioInstance, const SM: usize>(
    uart_tx: &mut PioUartTx<'_, PIO, SM>,
    uart_pipe_reader: &mut Reader<'_, NoopRawMutex, 64>,
) -> ! {
    let mut buf = [0; 64];
    loop {
        let n = (*uart_pipe_reader).read(&mut buf).await;
        let data = &buf[..n];
        log::debug!("[UART]: UART OUT: {:?}", data);
        for &byte in data {
            uart_tx.write_u8(byte).await;
        }
    }
}
