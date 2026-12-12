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
