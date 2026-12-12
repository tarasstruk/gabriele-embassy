use embassy_rp::clocks::clk_sys_freq;
use embassy_rp::peripherals::PIO1;
use embassy_rp::pio::program::pio_asm;
use embassy_rp::pio::{Common, Config as PioConf, ShiftConfig, ShiftDirection, StateMachine};
use fixed::types::extra::U8;

/// Detects the typewriter's confirmation pulse for each byte sent over UART.
///
/// `in_base` is not set, so it is 0 and `pin N` in `wait` means GPIO N:
/// - GPIO4 is UART1 TX (idles high, the start bit pulls it low);
/// - GPIO3 is the typewriter's confirmation line.
///
/// Every detected pulse pushes one word into the RX FIFO, which `pio_task_sm0` turns into `SIGNAL`.
pub fn setup_pio_task_sm0<'d>(pio: &mut Common<'d, PIO1>, sm: &mut StateMachine<'d, PIO1, 0>) {
    let prg = pio_asm!(
        ".wrap_target"
        // UART TX goes low: transmission of a byte has started (start bit)
        "  wait 0 pin 4"
        // UART TX goes high again: first high bit of the byte (or the stop bit)
        "  wait 1 pin 4"
        // confirmation line is low before the pulse
        "  wait 0 pin 3"
        // rising edge of the confirmation pulse
        "  wait 1 pin 3"
        // falling edge: the pulse has ended
        "  wait 0 pin 3"
        // shift one zero bit into ISR; autopush at threshold 1 sends it to the RX FIFO
        "  in null, 1",
        ".wrap"
    );
    let mut cfg = PioConf::default();
    cfg.use_program(&pio.load_program(&prg.program), &[]);

    // autopush after every bit, so each `in null, 1` produces one RX FIFO word;
    // the direction does not matter for a single zero bit
    cfg.shift_in = ShiftConfig {
        auto_fill: true,
        direction: ShiftDirection::Left,
        threshold: 1,
    };

    // 125 MHz system clock / 10 = 12.5 MHz, one instruction per 80 ns
    cfg.clock_divider = fixed::FixedU32::<U8>::from_num(10);
    sm.set_config(&cfg);
    sm.set_enable(true);
}

/// How long the confirmation line (GPIO3) must stay high before the TCP client is disconnected.
///
/// A connected typewriter holds GPIO3 low when idle and raises it for the confirmation pulse,
/// or longer while it is busy. A disconnected typewriter leaves GPIO3 pulled high by the board.
const CONFIRM_HIGH_TIMEOUT_MS: u32 = 1000;

/// PIO clock divider of the confirmation line watcher: 125 MHz system clock / 125 = 1 MHz.
const CONFIRM_WATCH_CLOCK_DIVIDER: u32 = 125;

/// PIO cycles per iteration of the `high` loop below.
const CONFIRM_WATCH_LOOP_CYCLES: u32 = 5;

/// Watches the confirmation line (GPIO3) and pushes one word into the RX FIFO
/// when it stays high for `CONFIRM_HIGH_TIMEOUT_MS`.
///
/// `jmp pin` would need GPIO3 to be handed over to PIO with `make_pio_pin`,
/// so the level is read with `in pins` instead (`in_base` is 0, so `in pins, 4` reads GPIO0..3).
pub fn setup_pio_task_sm1<'d>(pio: &mut Common<'d, PIO1>, sm: &mut StateMachine<'d, PIO1, 1>) {
    let prg = pio_asm!(
        // loop count from the TX FIFO, kept in OSR
        "  pull block"
        ".wrap_target"
        "top:"
        // the line must be low first (typewriter connected and idle),
        // so a typewriter that is disconnected at boot is not reported
        "  wait 0 pin 3"
        // the line goes high
        "  wait 1 pin 3"
        "  mov x, osr"
        "high:"
        // GPIO0..3 into ISR[31:28] (shift right)
        "  in pins, 4"
        // shift right by 31: ISR = GPIO3 in bit 0, everything else 0
        "  in null, 31"
        "  mov y, isr"
        // GPIO3 is low again: a normal pulse or a short busy period, start over
        "  jmp !y top"
        // still high: count down
        "  jmp x-- high"
        // high for the whole period: report it
        "  push noblock"
        ".wrap"
    );
    let mut cfg = PioConf::default();
    cfg.use_program(&pio.load_program(&prg.program), &[]);

    // no autopush: ISR is only a scratch register for reading GPIO3, `push` reports the event
    cfg.shift_in = ShiftConfig {
        auto_fill: false,
        direction: ShiftDirection::Right,
        threshold: 32,
    };

    cfg.clock_divider = fixed::FixedU32::<U8>::from_num(CONFIRM_WATCH_CLOCK_DIVIDER);
    sm.set_config(&cfg);

    let pio_hz = clk_sys_freq() / CONFIRM_WATCH_CLOCK_DIVIDER;
    let loops = pio_hz / 1000 * CONFIRM_HIGH_TIMEOUT_MS / CONFIRM_WATCH_LOOP_CYCLES;
    sm.tx().push(loops);
    sm.set_enable(true);
}
