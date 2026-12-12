use crate::{ECHO, INPUT, MACHINE_LOST, SIGNAL, UART_READY};
use cyw43_pio::PioSpi;
use defmt::{info, warn};
use embassy_rp::gpio::Output;
use embassy_rp::peripherals::{PIO0, PIO1};
use embassy_rp::pio::StateMachine;
use embassy_rp::uart::{Async, UartTx};
use embassy_time::{Duration, with_timeout};

#[embassy_executor::task]
pub async fn net_task(mut runner: embassy_net::Runner<'static, cyw43::NetDriver<'static>>) -> ! {
    runner.run().await
}

// signals when the "confirmation pulse" from typewriter is received
#[embassy_executor::task]
pub async fn pio_task_sm0(mut sm: StateMachine<'static, PIO1, 0>) -> ! {
    loop {
        let _ = sm.rx().wait_pull().await;
        SIGNAL.signal(());
    }
}

// signals when PIO reports that the confirmation line stayed high for too long
#[embassy_executor::task]
pub async fn pio_task_sm1(mut sm: StateMachine<'static, PIO1, 1>) -> ! {
    loop {
        let _ = sm.rx().wait_pull().await;
        warn!("confirmation line held high");
        MACHINE_LOST.signal(());
    }
}

#[embassy_executor::task]
pub async fn cyw43_task(
    runner: cyw43::Runner<'static, cyw43::SpiBus<Output<'static>, PioSpi<'static, PIO0, 0>>>,
) -> ! {
    runner.run().await
}

// these steps are done:
// - receive a byte from INPUT
// - transmit the byte to UART
// - wait for SIGNAL
// - produce ECHO
#[embassy_executor::task]
pub async fn uart_tx_task(mut tx: UartTx<'static, Async>) -> ! {
    // let uart_future = uart_writer(tx);
    // uart_future.await;
    loop {
        UART_READY.signal(());
        let byte = INPUT.wait().await;
        info!("INPUT: {:02x}", byte);
        let res = tx.write(&[byte]).await;
        info!("WRITTEN: {:02x} WITH RESULT {:?}", byte, res);
        // give up if the typewriter does not confirm, so the task is not stuck
        // when the typewriter is switched off in the middle of a session
        if with_timeout(Duration::from_secs(2), SIGNAL.wait())
            .await
            .is_err()
        {
            warn!("no confirmation for: {:02x}", byte);
            continue;
        }
        info!("SIGNAL RECV FOR: {:02x}", byte);
        ECHO.signal(byte);
        info!("byte is forwarded");
    }
}
