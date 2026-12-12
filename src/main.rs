#![no_std]
#![no_main]
#![allow(async_fn_in_trait)]

mod feedback;
mod setup_pio_1;
mod tasks;

use defmt::*;
use embassy_executor::Spawner;
use embassy_futures::select::{Either, select};
use embassy_rp::dma;
use embassy_rp::peripherals::{DMA_CH0, DMA_CH1, DMA_CH2, PIO0, PIO1, UART1};
use embassy_rp::pio::Pio;
use {defmt_rtt as _, panic_probe as _};

use crate::feedback::{MachineFeedback, check_feedback};
use crate::setup_pio_1::{setup_pio_task_sm0, setup_pio_task_sm1};
use crate::tasks::{cyw43_task, net_task, pio_task_sm0, pio_task_sm1, uart_tx_task};
use cyw43::{A4, Aligned, JoinOptions};
use cyw43_pio::{DEFAULT_CLOCK_DIVIDER, PioSpi};
use embassy_net::StackResources;
use embassy_net::tcp::TcpSocket;
use embassy_rp::clocks::RoscRng;
use embassy_rp::gpio::{Level, Output};
use embassy_rp::uart::{Async, InterruptHandler as UARTInterruptHandler, Uart};
use embassy_rp::{bind_interrupts, uart};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Timer, with_timeout};
use embedded_io_async::Write;
use gabriele::machine::{InstructionSender, Machine};
use gabriele::printing::Instruction;
use gabriele::symbol::Symbol;
#[allow(unused)] // used by the disabled IP address printing
use heapless::String;
use static_cell::StaticCell;

#[defmt::panic_handler]
fn panic() -> ! {
    panic_probe::hard_fault();
}

static SIGNAL: Signal<CriticalSectionRawMutex, ()> = Signal::new();
static UART_READY: Signal<CriticalSectionRawMutex, ()> = Signal::new();
static INPUT: Signal<CriticalSectionRawMutex, u8> = Signal::new();
static ECHO: Signal<CriticalSectionRawMutex, u8> = Signal::new();
// confirmation line stayed high for too long (typewriter gone): the TCP client gets disconnected
static MACHINE_LOST: Signal<CriticalSectionRawMutex, ()> = Signal::new();

static START_SEQ: [u8; 4] = [0xA1, 0x00, 0xA2, 0x00];
static STOP_SEQ: [u8; 4] = [0xA3, 0x00, 0xA0, 0x00];

bind_interrupts!(struct Irqs {
    PIO1_IRQ_0 => embassy_rp::pio::InterruptHandler<PIO1>;
    PIO0_IRQ_0 => embassy_rp::pio::InterruptHandler<PIO0>;
    UART1_IRQ  => UARTInterruptHandler<UART1>;
    DMA_IRQ_0  => dma::InterruptHandler<DMA_CH0>, dma::InterruptHandler<DMA_CH1>, dma::InterruptHandler<DMA_CH2>;
});

struct BytesSender;

impl InstructionSender for BytesSender {
    async fn send(&self, instr: Instruction) {
        match instr {
            Instruction::SendBytes(word) => {
                let _ = transmit_bytes(&word.to_be_bytes()).await;
            }
            Instruction::Halt => {}
        }
    }
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    info!("spawner started");
    let p = embassy_rp::init(embassy_rp::config::Config::default());

    // Create UART writer
    let mut uart_config = uart::Config::default();
    uart_config.baudrate = 4800;
    let uart: Uart<'_, Async> = Uart::new(
        p.UART1,
        p.PIN_4,
        p.PIN_5,
        Irqs,
        p.DMA_CH1,
        p.DMA_CH2,
        uart_config,
    );

    let (uart_tx, mut uart_rx) = uart.split();

    let mut rts_pin = Output::new(p.PIN_7, Level::High);

    // PIO machinery
    let Pio {
        mut common,
        mut sm0,
        mut sm1,
        ..
    } = Pio::new(p.PIO1, Irqs);

    setup_pio_task_sm0(&mut common, &mut sm0);
    setup_pio_task_sm1(&mut common, &mut sm1);
    spawner.spawn(unwrap!(pio_task_sm1(sm1)));

    // WiFi

    // cyw43 requires 4-byte aligned firmware and nvram blobs
    static FW: &Aligned<A4, [u8]> = &Aligned(*include_bytes!("../cyw43-firmware/43439A0.bin"));
    static NVRAM: &Aligned<A4, [u8]> =
        &Aligned(*include_bytes!("../cyw43-firmware/nvram_rp2040.bin"));
    let clm = include_bytes!("../cyw43-firmware/43439A0_clm.bin");

    let pwr = Output::new(p.PIN_23, Level::Low);
    let cs = Output::new(p.PIN_25, Level::High);
    let mut pio = Pio::new(p.PIO0, Irqs);
    let spi = PioSpi::new(
        &mut pio.common,
        pio.sm0,
        DEFAULT_CLOCK_DIVIDER,
        pio.irq0,
        cs,
        p.PIN_24,
        p.PIN_29,
        dma::Channel::new(p.DMA_CH0, Irqs),
    );

    static STATE: StaticCell<cyw43::State> = StaticCell::new();
    let state = STATE.init(cyw43::State::new());
    let (net_device, mut control, runner) = cyw43::new(state, pwr, spi, FW, NVRAM).await;

    spawner.spawn(unwrap!(cyw43_task(runner)));

    control.init(clm).await;
    control
        .set_power_management(cyw43::PowerManagementMode::PowerSave)
        .await;

    let config = embassy_net::Config::dhcpv4(Default::default());

    // Generate random seed
    let mut rng = RoscRng;
    let seed = rng.next_u64();

    // Init network stack
    static RESOURCES: StaticCell<StackResources<3>> = StaticCell::new();
    let (stack, runner) = embassy_net::new(
        net_device,
        config,
        RESOURCES.init(StackResources::new()),
        seed,
    );

    spawner.spawn(unwrap!(net_task(runner)));

    let wifi_net: &str = str::from_utf8(include_bytes!("../wifi_net")).unwrap();
    let wifi_pass = include_bytes!("../wifi_pass");

    while let Err(_err) = control.join(wifi_net, JoinOptions::new(wifi_pass)).await {
        info!("join wifi network failed");
    }

    info!("waiting for link...");
    stack.wait_link_up().await;

    info!("waiting for DHCP...");
    stack.wait_config_up().await;

    // And now we can use it!
    info!("Stack is up!");

    #[allow(unused)] // used by the disabled IP address printing
    let connection_cfg = stack.config_v4();

    // Start PIO
    spawner.spawn(unwrap!(pio_task_sm0(sm0)));

    // Start UART
    spawner.spawn(unwrap!(uart_tx_task(uart_tx)));

    let mut rx_buffer = [0; 1];
    let mut tx_buffer = [0; 1];
    let mut buf = [0; 1];

    let _ = UART_READY.wait().await;
    info!("UART is ready...");

    #[allow(unused)] // used by the disabled greeting printing
    let db: &'static [Symbol] = &gabriele::wheels::standard::SYMBOLS;
    #[allow(unused)] // used by the disabled greeting printing
    let mut machine = Machine::new(BytesSender);

    'session: loop {
        let mut socket = TcpSocket::new(stack, &mut rx_buffer, &mut tx_buffer);
        socket.set_timeout(Some(Duration::from_secs(120)));

        // release RTS pin (pull up)
        rts_pin.set_high();
        control.gpio_set(0, false).await;
        info!("Listening on TCP:1234...");
        if let Err(e) = socket.accept(1234).await {
            warn!("accept error: {:?}", e);
            continue;
        }

        info!("Received connection from {:?}", socket.remote_endpoint());

        // set RTS pin (pull down)
        rts_pin.set_low();
        Timer::after(Duration::from_millis(50)).await;

        control.gpio_set(0, true).await;

        // drop leftovers of the previous session
        MACHINE_LOST.reset();
        SIGNAL.reset();
        ECHO.reset();

        if transmit_bytes(&START_SEQ).await.is_err() {
            error!("Machine did not confirm the start sequence, reconnecting...");
            socket.abort();
            let _ = with_timeout(Duration::from_millis(100), socket.flush()).await;
            continue;
        }

        if let Ok(MachineFeedback::Started) = check_feedback(&mut uart_rx).await {
            info!("Machine acknowledged start sequence");
        } else {
            error!("Machine did not acknowledge start sequence, reconnecting...");
            socket.abort();
            continue;
        };

        Timer::after(Duration::from_millis(100)).await;
        info!("Machine is ready...");
        // greeting and IP address printing is disabled for now
        // machine.print("Hallo Gabriele\n", db).await;
        //
        // if let Some(cfg) = connection_cfg.clone() {
        //     let ip = cfg.address.address();
        //     let mut buf: String<20> = String::new();
        //     core::fmt::Write::write_fmt(&mut buf, format_args!("{}\n", ip)).unwrap();
        //     machine.print(buf.as_str(), db).await;
        // }

        loop {
            let read = match select(socket.read(&mut buf), MACHINE_LOST.wait()).await {
                Either::First(read) => read,
                Either::Second(()) => {
                    disconnect(&mut socket).await;
                    continue 'session;
                }
            };
            let _n = match read {
                Ok(0) => {
                    warn!("read EOF");
                    break;
                }
                Ok(n) => n,
                Err(e) => {
                    warn!("read error: {:?}", e);
                    break;
                }
            };

            info!("recv: {:02x}", buf[0]);

            // push the received byte it into INPUT
            INPUT.signal(buf[0]);

            // wait for ECHO upt to 2 sec
            let echo = match select(
                with_timeout(Duration::from_secs(2), ECHO.wait()),
                MACHINE_LOST.wait(),
            )
            .await
            {
                Either::First(echo) => echo,
                Either::Second(()) => {
                    disconnect(&mut socket).await;
                    continue 'session;
                }
            };
            if let Ok(echo) = echo {
                info!("echo: {:02x}", echo);
                match socket.write_all(&[echo]).await {
                    Ok(()) => {
                        // can accept a new byte from input
                    }
                    Err(e) => {
                        warn!("write error: {:?}", e);
                        break;
                    }
                };
            } else {
                warn!("echo has not arrived, reconnecting...");
                socket.abort();
                let _ = socket.flush().await;
                break;
            };
        } // end inner loop

        Timer::after(Duration::from_millis(500)).await;
        if transmit_bytes(&STOP_SEQ).await.is_err() {
            error!("Machine did not confirm the stop sequence, reconnecting...");
            continue;
        }

        if let Ok(MachineFeedback::Stopped) = check_feedback(&mut uart_rx).await {
            info!("Machine acknowledged stop sequence");
        } else {
            error!("Machine did not acknowledge the stop sequence, reconnecting...");
        };

        Timer::after(Duration::from_millis(500)).await;
    }
}

// the typewriter is gone, drop the TCP client without the stop sequence
async fn disconnect(socket: &mut TcpSocket<'_>) {
    warn!("typewriter lost, disconnecting the TCP client...");
    socket.abort();
    let _ = with_timeout(Duration::from_millis(100), socket.flush()).await;
}

// sends the bytes one by one, waiting for the typewriter to confirm each of them;
// `uart_tx_task` gives up on a byte after 2 s, so 3 s here means "no confirmation"
async fn transmit_bytes(seq: &[u8]) -> Result<(), ()> {
    for (i, b) in seq.iter().enumerate() {
        info!("sending byte {:02x} number {}", b, i);
        INPUT.signal(*b);
        let Ok(echo) = with_timeout(Duration::from_secs(3), ECHO.wait()).await else {
            warn!("no echo for byte {:02x} number {}", b, i);
            return Err(());
        };
        info!("echo {:02x} received", echo);
        let delay = if (i + 1).is_multiple_of(2) { 50 } else { 20 };
        info!("delay {}", delay);
        Timer::after(Duration::from_millis(delay)).await;
    }
    Ok(())
}
